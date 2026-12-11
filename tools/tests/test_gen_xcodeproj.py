"""The generated Xcode project is current, parses, and lists every Swift file of the app and test targets."""
from __future__ import annotations

import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))

import gen_xcodeproj  # noqa: E402

PBXPROJ = ROOT / "ios" / "TopGun" / "TopGun.xcodeproj" / "project.pbxproj"
ID = re.compile(r"^[0-9A-F]{24}$")


def parse(text: str):
    """A minimal old-style (OpenStep) plist parser: dicts, arrays, and strings."""
    tokens = re.findall(r'/\*.*?\*/|//[^\n]*|"(?:\\.|[^"\\])*"|[{}()=;,]|[^\s{}()=;,"]+', text, re.S)
    tokens = [t for t in tokens if not t.startswith("/*") and not t.startswith("//")]
    pos = 0

    def value():
        nonlocal pos
        t = tokens[pos]
        pos += 1
        if t == "{":
            d = {}
            while tokens[pos] != "}":
                k = value()
                assert tokens[pos] == "=", tokens[pos - 3:pos + 3]
                pos += 1
                d[k] = value()
                assert tokens[pos] == ";", tokens[pos - 3:pos + 3]
                pos += 1
            pos += 1
            return d
        if t == "(":
            a = []
            while tokens[pos] != ")":
                a.append(value())
                if tokens[pos] == ",":
                    pos += 1
            pos += 1
            return a
        if t.startswith('"'):
            return bytes(t[1:-1], "utf-8").decode("unicode_escape")
        return t

    root = value()
    assert pos == len(tokens), "trailing tokens"
    return root


def load():
    return parse(PBXPROJ.read_text())


def test_committed_project_is_current():
    assert gen_xcodeproj.main(["--check"]) == 0


def test_every_reference_resolves():
    root = load()
    objects = root["objects"]
    assert root["rootObject"] in objects

    def walk(v):
        if isinstance(v, dict):
            for x in v.values():
                yield from walk(x)
        elif isinstance(v, list):
            for x in v:
                yield from walk(x)
        elif isinstance(v, str) and ID.match(v):
            yield v

    for oid, obj in objects.items():
        assert ID.match(oid)
        assert "isa" in obj
        for ref in walk({k: v for k, v in obj.items() if k != "TargetAttributes"}):
            assert ref in objects, f"{oid} refers to missing {ref}"


def _sources_of(objects, target_name):
    target = next(o for o in objects.values() if o["isa"] == "PBXNativeTarget" and o["name"] == target_name)
    names = []
    for phase_id in target["buildPhases"]:
        phase = objects[phase_id]
        if phase["isa"] != "PBXSourcesBuildPhase":
            continue
        for bf in phase["files"]:
            names.append(objects[objects[bf]["fileRef"]]["path"])
    return target, sorted(names)


def test_targets_compile_every_swift_file_on_disk():
    objects = load()["objects"]
    app, app_sources = _sources_of(objects, "TopGun")
    on_disk = sorted(p.name for g in gen_xcodeproj.APP_GROUPS
                     for p in (ROOT / "ios" / "TopGun" / "TopGun" / g).glob("*.swift"))
    assert app_sources == on_disk
    assert {"TopGunApp.swift", "AppEnvironment.swift", "HUDView.swift", "FlightSession.swift"} <= set(app_sources)
    _, test_sources = _sources_of(objects, "TopGunTests")
    assert test_sources == ["HandPoseClipTests.swift", "JPEGDecoderTests.swift", "LocalRecorderTests.swift",
                            "ObjectTrackerClipTests.swift"]
    assert app["productType"] == "com.apple.product-type.application"


def test_settings_follow_the_blueprint():
    objects = load()["objects"]
    app = next(o for o in objects.values() if o["isa"] == "PBXNativeTarget" and o["name"] == "TopGun")
    for cid in objects[app["buildConfigurationList"]]["buildConfigurations"]:
        s = objects[cid]["buildSettings"]
        assert s["IPHONEOS_DEPLOYMENT_TARGET"] == "17.0"
        assert s["TARGETED_DEVICE_FAMILY"] == "1"
        assert s["SWIFT_STRICT_CONCURRENCY"] == "complete"
        assert s["SWIFT_VERSION"] == "5.0"
        assert s["INFOPLIST_FILE"] == "TopGun/App/Info.plist"
    tests = next(o for o in objects.values() if o["isa"] == "PBXNativeTarget" and o["name"] == "TopGunTests")
    for cid in objects[tests["buildConfigurationList"]]["buildConfigurations"]:
        s = objects[cid]["buildSettings"]
        assert s["BUNDLE_LOADER"] == "$(TEST_HOST)"
        assert s["TEST_HOST"].endswith("TopGun.app/$(BUNDLE_EXECUTABLE_FOLDER_PATH)/TopGun")
    pkg = [o for o in objects.values() if o["isa"] == "XCLocalSwiftPackageReference"]
    assert [p["relativePath"] for p in pkg] == ["../TopGunKit"]
    assert (ROOT / "ios" / "TopGunKit" / "Package.swift").exists()


def test_info_plist_has_the_usage_strings_of_6_1():
    text = (ROOT / "ios" / "TopGun" / "TopGun" / "App" / "Info.plist").read_text()
    for key in ["NSLocalNetworkUsageDescription", "NSCameraUsageDescription", "NSPhotoLibraryAddUsageDescription",
                "UIFileSharingEnabled", "LSSupportsOpeningDocumentsInPlace", "UIInterfaceOrientationLandscapeRight",
                "UIStatusBarHidden"]:
        assert f"<key>{key}</key>" in text or f"<string>{key}</string>" in text, key
    assert "UIBackgroundModes" not in text, "the app never runs in the background (6.1)"
