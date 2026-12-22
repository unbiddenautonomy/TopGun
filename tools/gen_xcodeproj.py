#!/usr/bin/env python3
"""Generates ios/TopGun/TopGun.xcodeproj (blueprint 6.1) from the files on disk.

The project is generated, not hand-edited, so that it can be written and checked without a Mac. Object ids are
derived from stable names, so the output only changes when the file list or a setting changes.

    python3 tools/gen_xcodeproj.py           write the project
    python3 tools/gen_xcodeproj.py --check   exit 1 if the committed project differs from a fresh one

Layout written:
    TopGun.xcodeproj/project.pbxproj
    TopGun.xcodeproj/project.xcworkspace/contents.xcworkspacedata
    TopGun.xcodeproj/xcshareddata/xcschemes/TopGun.xcscheme

Targets: TopGun (iOS 17 app, iPhone only) linking the local package ../TopGunKit, and TopGunTests (unit tests hosted
by the app, with the Fixtures folder as a resource). Signing is automatic with no team: pick yours in Xcode once.
"""
from __future__ import annotations

import argparse
import hashlib
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
IOS = ROOT / "ios" / "TopGun"
PROJECT = IOS / "TopGun.xcodeproj"

APP = "TopGun"
TESTS = "TopGunTests"
APP_GROUPS = ["App", "Link", "Video", "Vision", "Control", "Recording", "Flight", "UI"]
BUNDLE_ID = "com.example.topgun"          # placeholder: change to your own reverse-DNS id before signing
DEPLOYMENT = "17.0"


def oid(*parts: str) -> str:
    """A stable 24-hex-digit object id."""
    return hashlib.md5("/".join(parts).encode()).hexdigest()[:24].upper()


def q(s: str) -> str:
    """Quotes a value when the old-style plist grammar needs it."""
    safe = set("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_$/:.")
    if s and all(c in safe for c in s):
        return s
    return '"' + s.replace("\\", "\\\\").replace('"', '\\"') + '"'


def render(value, indent: int) -> str:
    pad = "\t" * indent
    if isinstance(value, dict):
        lines = ["{"]
        for k, v in value.items():
            lines.append(f"{pad}\t{q(k)} = {render(v, indent + 1)};")
        lines.append(pad + "}")
        return "\n".join(lines)
    if isinstance(value, list):
        if not value:
            return "(\n" + pad + ")"
        lines = ["("]
        for v in value:
            lines.append(f"{pad}\t{render(v, indent + 1)},")
        lines.append(pad + ")")
        return "\n".join(lines)
    return q(str(value))


class Project:
    def __init__(self) -> None:
        self.objects: dict[str, dict] = {}
        self.comments: dict[str, str] = {}

    def add(self, key: str, comment: str, obj: dict) -> str:
        i = oid(key)
        assert i not in self.objects, key
        self.objects[i] = obj
        self.comments[i] = comment
        return i


def swift_files(folder: Path) -> list[Path]:
    return sorted(p for p in folder.glob("*.swift") if p.is_file())


def app_settings(debug: bool) -> dict:
    s = {
        "ASSETCATALOG_COMPILER_GENERATE_SWIFT_ASSET_SYMBOL_EXTENSIONS": "NO",
        "CODE_SIGN_STYLE": "Automatic",
        "CURRENT_PROJECT_VERSION": "1",
        "DEVELOPMENT_TEAM": "",
        "ENABLE_PREVIEWS": "NO",
        "GENERATE_INFOPLIST_FILE": "NO",
        "INFOPLIST_FILE": "TopGun/App/Info.plist",
        "IPHONEOS_DEPLOYMENT_TARGET": DEPLOYMENT,
        "LD_RUNPATH_SEARCH_PATHS": ["$(inherited)", "@executable_path/Frameworks"],
        "MARKETING_VERSION": "1.0",
        "PRODUCT_BUNDLE_IDENTIFIER": BUNDLE_ID,
        "PRODUCT_NAME": "$(TARGET_NAME)",
        "SUPPORTED_PLATFORMS": "iphoneos iphonesimulator",
        "SUPPORTS_MACCATALYST": "NO",
        "SUPPORTS_MAC_DESIGNED_FOR_IPHONE_IPAD": "NO",
        "SWIFT_EMIT_LOC_STRINGS": "NO",
        "SWIFT_STRICT_CONCURRENCY": "complete",
        "SWIFT_VERSION": "5.0",
        "TARGETED_DEVICE_FAMILY": "1",
    }
    return dict(sorted(s.items()))


def test_settings(debug: bool) -> dict:
    s = {
        "BUNDLE_LOADER": "$(TEST_HOST)",
        "CODE_SIGN_STYLE": "Automatic",
        "CURRENT_PROJECT_VERSION": "1",
        "DEVELOPMENT_TEAM": "",
        "GENERATE_INFOPLIST_FILE": "YES",
        "IPHONEOS_DEPLOYMENT_TARGET": DEPLOYMENT,
        "MARKETING_VERSION": "1.0",
        "PRODUCT_BUNDLE_IDENTIFIER": BUNDLE_ID + ".tests",
        "PRODUCT_NAME": "$(TARGET_NAME)",
        "SUPPORTED_PLATFORMS": "iphoneos iphonesimulator",
        "SWIFT_EMIT_LOC_STRINGS": "NO",
        "SWIFT_STRICT_CONCURRENCY": "complete",
        "SWIFT_VERSION": "5.0",
        "TARGETED_DEVICE_FAMILY": "1",
        "TEST_HOST": "$(BUILT_PRODUCTS_DIR)/TopGun.app/$(BUNDLE_EXECUTABLE_FOLDER_PATH)/TopGun",
    }
    return dict(sorted(s.items()))


def project_settings(debug: bool) -> dict:
    s = {
        "ALWAYS_SEARCH_USER_PATHS": "NO",
        "CLANG_ANALYZER_NONNULL": "YES",
        "CLANG_CXX_LANGUAGE_STANDARD": "gnu++20",
        "CLANG_ENABLE_MODULES": "YES",
        "CLANG_ENABLE_OBJC_ARC": "YES",
        "CLANG_WARN_BLOCK_CAPTURE_AUTORELEASING": "YES",
        "CLANG_WARN_BOOL_CONVERSION": "YES",
        "CLANG_WARN_CONSTANT_CONVERSION": "YES",
        "CLANG_WARN_DOCUMENTATION_COMMENTS": "YES",
        "CLANG_WARN_EMPTY_BODY": "YES",
        "CLANG_WARN_ENUM_CONVERSION": "YES",
        "CLANG_WARN_INFINITE_RECURSION": "YES",
        "CLANG_WARN_INT_CONVERSION": "YES",
        "CLANG_WARN_UNREACHABLE_CODE": "YES",
        "COPY_PHASE_STRIP": "NO",
        "DEBUG_INFORMATION_FORMAT": "dwarf" if debug else "dwarf-with-dsym",
        "ENABLE_NS_ASSERTIONS": "YES" if debug else "NO",
        "ENABLE_STRICT_OBJC_MSGSEND": "YES",
        "ENABLE_TESTABILITY": "YES" if debug else "NO",
        "ENABLE_USER_SCRIPT_SANDBOXING": "YES",
        "GCC_C_LANGUAGE_STANDARD": "gnu17",
        "GCC_NO_COMMON_BLOCKS": "YES",
        "GCC_WARN_64_TO_32_BIT_CONVERSION": "YES",
        "GCC_WARN_UNDECLARED_SELECTOR": "YES",
        "GCC_WARN_UNINITIALIZED_AUTOS": "YES_AGGRESSIVE",
        "GCC_WARN_UNUSED_FUNCTION": "YES",
        "GCC_WARN_UNUSED_VARIABLE": "YES",
        "IPHONEOS_DEPLOYMENT_TARGET": DEPLOYMENT,
        "MTL_ENABLE_DEBUG_INFO": "INCLUDE_SOURCE" if debug else "NO",
        "SDKROOT": "iphoneos",
        "SWIFT_COMPILATION_MODE": "singlefile" if debug else "wholemodule",
        "SWIFT_OPTIMIZATION_LEVEL": "-Onone" if debug else "-O",
    }
    if debug:
        s["GCC_OPTIMIZATION_LEVEL"] = "0"
        s["ONLY_ACTIVE_ARCH"] = "YES"
        s["SWIFT_ACTIVE_COMPILATION_CONDITIONS"] = "DEBUG $(inherited)"
    else:
        s["VALIDATE_PRODUCT"] = "YES"
    return dict(sorted(s.items()))


def build() -> tuple[str, str]:
    p = Project()
    proj_id = oid("project")

    def file_ref(key: str, comment: str, **extra) -> str:
        obj = {"isa": "PBXFileReference"}
        obj.update(extra)
        return p.add("ref/" + key, comment, dict(sorted(obj.items(), key=lambda kv: (kv[0] != "isa", kv[0]))))

    def build_file(key: str, ref: str, name: str, phase: str) -> str:
        return p.add("bf/" + key, f"{name} in {phase}", {"isa": "PBXBuildFile", "fileRef": ref})

    def group(key: str, name: str, children: list[str], path: str | None = None) -> str:
        obj: dict = {"isa": "PBXGroup", "children": children}
        if path is not None:
            obj["path"] = path
        else:
            obj["name"] = name
        obj["sourceTree"] = "<group>"
        return p.add("group/" + key, name, obj)

    # App sources, one group per folder of 6.1.
    app_sources: list[tuple[str, str]] = []          # (build file id, name)
    app_children: list[str] = []
    for g in APP_GROUPS:
        folder = IOS / APP / g
        kids: list[str] = []
        for f in swift_files(folder):
            rel = f"{APP}/{g}/{f.name}"
            r = file_ref(rel, f.name, lastKnownFileType="sourcecode.swift", path=f.name, sourceTree="<group>")
            kids.append(r)
            app_sources.append((build_file(rel, r, f.name, "Sources"), f.name))
        if g == "App" and (folder / "Info.plist").exists():
            kids.append(file_ref(f"{APP}/App/Info.plist", "Info.plist", lastKnownFileType="text.plist.xml",
                                 path="Info.plist", sourceTree="<group>"))
        app_children.append(group(f"{APP}/{g}", g, kids, path=g))
    app_group = group(APP, APP, app_children, path=APP)

    # Test sources and the Fixtures folder.
    test_sources: list[tuple[str, str]] = []
    test_children: list[str] = []
    for f in swift_files(IOS / TESTS):
        rel = f"{TESTS}/{f.name}"
        r = file_ref(rel, f.name, lastKnownFileType="sourcecode.swift", path=f.name, sourceTree="<group>")
        test_children.append(r)
        test_sources.append((build_file(rel, r, f.name, "Sources"), f.name))
    fixtures_ref = file_ref(f"{TESTS}/Fixtures", "Fixtures", lastKnownFileType="folder", path="Fixtures",
                            sourceTree="<group>")
    test_children.append(fixtures_ref)
    fixtures_bf = build_file(f"{TESTS}/Fixtures", fixtures_ref, "Fixtures", "Resources")
    test_group = group(TESTS, TESTS, test_children, path=TESTS)

    # Local package.
    pkg_folder = file_ref("TopGunKit", "TopGunKit", lastKnownFileType="wrapper", name="TopGunKit",
                          path="../TopGunKit", sourceTree="<group>")
    packages_group = group("Packages", "Packages", [pkg_folder])
    pkg_ref = p.add("pkgref/TopGunKit", 'XCLocalSwiftPackageReference "../TopGunKit"',
                    {"isa": "XCLocalSwiftPackageReference", "relativePath": "../TopGunKit"})
    app_pkg_dep = p.add("pkgdep/app/TopGunKit", "TopGunKit",
                        {"isa": "XCSwiftPackageProductDependency", "productName": "TopGunKit"})
    test_pkg_dep = p.add("pkgdep/tests/TopGunKit", "TopGunKit",
                         {"isa": "XCSwiftPackageProductDependency", "productName": "TopGunKit"})
    pkg_bf = p.add("bf/app/TopGunKit", "TopGunKit in Frameworks", {"isa": "PBXBuildFile", "productRef": app_pkg_dep})

    # Products.
    app_product = file_ref("product/app", f"{APP}.app", explicitFileType="wrapper.application", includeInIndex="0",
                           path=f"{APP}.app", sourceTree="BUILT_PRODUCTS_DIR")
    test_product = file_ref("product/tests", f"{TESTS}.xctest", explicitFileType="wrapper.cfbundle",
                            includeInIndex="0", path=f"{TESTS}.xctest", sourceTree="BUILT_PRODUCTS_DIR")
    products_group = group("Products", "Products", [app_product, test_product])
    main_group = p.add("group/main", "", {"isa": "PBXGroup",
                                          "children": [app_group, test_group, packages_group, products_group],
                                          "sourceTree": "<group>"})

    # Build phases.
    def phase(key: str, isa: str, name: str, files: list[str]) -> str:
        return p.add("phase/" + key, name, {"isa": isa, "buildActionMask": "2147483647", "files": files,
                                            "runOnlyForDeploymentPostprocessing": "0"})

    app_sources_phase = phase("app/sources", "PBXSourcesBuildPhase", "Sources", [b for b, _ in app_sources])
    app_frameworks_phase = phase("app/frameworks", "PBXFrameworksBuildPhase", "Frameworks", [pkg_bf])
    app_resources_phase = phase("app/resources", "PBXResourcesBuildPhase", "Resources", [])
    test_sources_phase = phase("tests/sources", "PBXSourcesBuildPhase", "Sources", [b for b, _ in test_sources])
    test_frameworks_phase = phase("tests/frameworks", "PBXFrameworksBuildPhase", "Frameworks", [])
    test_resources_phase = phase("tests/resources", "PBXResourcesBuildPhase", "Resources", [fixtures_bf])

    # Configurations.
    def config_list(key: str, name: str, make) -> str:
        debug = p.add(f"config/{key}/Debug", "Debug", {"isa": "XCBuildConfiguration",
                                                        "buildSettings": make(True), "name": "Debug"})
        release = p.add(f"config/{key}/Release", "Release", {"isa": "XCBuildConfiguration",
                                                              "buildSettings": make(False), "name": "Release"})
        return p.add(f"configlist/{key}", f'Build configuration list for {name}',
                     {"isa": "XCConfigurationList", "buildConfigurations": [debug, release],
                      "defaultConfigurationIsVisible": "0", "defaultConfigurationName": "Release"})

    proj_configs = config_list("project", 'PBXProject "TopGun"', project_settings)
    app_configs = config_list("app", f'PBXNativeTarget "{APP}"', app_settings)
    test_configs = config_list("tests", f'PBXNativeTarget "{TESTS}"', test_settings)

    # Targets.
    app_target = oid("target/app")
    test_target = oid("target/tests")
    proxy = p.add("proxy/tests-app", "PBXContainerItemProxy",
                  {"isa": "PBXContainerItemProxy", "containerPortal": proj_id, "proxyType": "1",
                   "remoteGlobalIDString": app_target, "remoteInfo": APP})
    dependency = p.add("dependency/tests-app", "PBXTargetDependency",
                       {"isa": "PBXTargetDependency", "target": app_target, "targetProxy": proxy})
    p.objects[app_target] = {
        "isa": "PBXNativeTarget", "buildConfigurationList": app_configs,
        "buildPhases": [app_sources_phase, app_frameworks_phase, app_resources_phase], "buildRules": [],
        "dependencies": [], "name": APP, "packageProductDependencies": [app_pkg_dep], "productName": APP,
        "productReference": app_product, "productType": "com.apple.product-type.application",
    }
    p.comments[app_target] = APP
    p.objects[test_target] = {
        "isa": "PBXNativeTarget", "buildConfigurationList": test_configs,
        "buildPhases": [test_sources_phase, test_frameworks_phase, test_resources_phase], "buildRules": [],
        "dependencies": [dependency], "name": TESTS,
        # Built for the module, linked through the host app (BUNDLE_LOADER), so its types exist once.
        "packageProductDependencies": [test_pkg_dep], "productName": TESTS,
        "productReference": test_product, "productType": "com.apple.product-type.bundle.unit-test",
    }
    p.comments[test_target] = TESTS

    p.objects[proj_id] = {
        "isa": "PBXProject",
        "attributes": {
            "BuildIndependentTargetsInParallel": "1", "LastSwiftUpdateCheck": "1600", "LastUpgradeCheck": "1600",
            "TargetAttributes": {app_target: {"CreatedOnToolsVersion": "16.0"},
                                 test_target: {"CreatedOnToolsVersion": "16.0", "TestTargetID": app_target}},
        },
        "buildConfigurationList": proj_configs, "compatibilityVersion": "Xcode 15.0", "developmentRegion": "en",
        "hasScannedForEncodings": "0", "knownRegions": ["en", "Base"], "mainGroup": main_group,
        "packageReferences": [pkg_ref], "productRefGroup": products_group, "projectDirPath": "", "projectRoot": "",
        "targets": [app_target, test_target],
    }
    p.comments[proj_id] = 'Project object'

    # Write objects grouped by isa, sorted by id, like Xcode does.
    by_isa: dict[str, list[str]] = {}
    for i, o in p.objects.items():
        by_isa.setdefault(o["isa"], []).append(i)
    out = ["// !$*UTF8*$!", "{", "\tarchiveVersion = 1;", "\tclasses = {", "\t};", "\tobjectVersion = 60;",
           "\tobjects = {"]
    for isa in sorted(by_isa):
        out.append("")
        out.append(f"/* Begin {isa} section */")
        for i in sorted(by_isa[isa]):
            body = render(p.objects[i], 2)
            note = f" /* {p.comments[i]} */" if p.comments[i] else ""
            out.append(f"\t\t{i}{note} = {body};")
        out.append(f"/* End {isa} section */")
    out += ["\t};", f"\trootObject = {proj_id} /* Project object */;", "}", ""]
    pbxproj = "\n".join(out)

    scheme = SCHEME.format(app=app_target, tests=test_target)
    return pbxproj, scheme


SCHEME = """<?xml version="1.0" encoding="UTF-8"?>
<Scheme LastUpgradeVersion = "1600" version = "1.7">
   <BuildAction parallelizeBuildables = "YES" buildImplicitDependencies = "YES">
      <BuildActionEntries>
         <BuildActionEntry buildForTesting = "YES" buildForRunning = "YES" buildForProfiling = "YES" buildForArchiving = "YES" buildForAnalyzing = "YES">
            <BuildableReference BuildableIdentifier = "primary" BlueprintIdentifier = "{app}" BuildableName = "TopGun.app" BlueprintName = "TopGun" ReferencedContainer = "container:TopGun.xcodeproj">
            </BuildableReference>
         </BuildActionEntry>
      </BuildActionEntries>
   </BuildAction>
   <TestAction buildConfiguration = "Debug" selectedDebuggerIdentifier = "Xcode.DebuggerFoundation.Debugger.LLDB" selectedLauncherIdentifier = "Xcode.DebuggerFoundation.Launcher.LLDB" shouldUseLaunchSchemeArgsEnv = "YES" shouldAutocreateTestPlan = "YES">
      <Testables>
         <TestableReference skipped = "NO" parallelizable = "NO">
            <BuildableReference BuildableIdentifier = "primary" BlueprintIdentifier = "{tests}" BuildableName = "TopGunTests.xctest" BlueprintName = "TopGunTests" ReferencedContainer = "container:TopGun.xcodeproj">
            </BuildableReference>
         </TestableReference>
      </Testables>
   </TestAction>
   <LaunchAction buildConfiguration = "Debug" selectedDebuggerIdentifier = "Xcode.DebuggerFoundation.Debugger.LLDB" selectedLauncherIdentifier = "Xcode.DebuggerFoundation.Launcher.LLDB" launchStyle = "0" useCustomWorkingDirectory = "NO" ignoresPersistentStateOnLaunch = "NO" debugDocumentVersioning = "YES" debugServiceExtension = "internal" allowLocationSimulation = "NO">
      <BuildableProductRunnable runnableDebuggingMode = "0">
         <BuildableReference BuildableIdentifier = "primary" BlueprintIdentifier = "{app}" BuildableName = "TopGun.app" BlueprintName = "TopGun" ReferencedContainer = "container:TopGun.xcodeproj">
         </BuildableReference>
      </BuildableProductRunnable>
      <CommandLineArguments>
         <CommandLineArgument argument = "-TGDroneHost 192.168.1.20" isEnabled = "NO">
         </CommandLineArgument>
      </CommandLineArguments>
   </LaunchAction>
   <ProfileAction buildConfiguration = "Release" shouldUseLaunchSchemeArgsEnv = "YES" savedToolIdentifier = "" useCustomWorkingDirectory = "NO" debugDocumentVersioning = "YES">
      <BuildableProductRunnable runnableDebuggingMode = "0">
         <BuildableReference BuildableIdentifier = "primary" BlueprintIdentifier = "{app}" BuildableName = "TopGun.app" BlueprintName = "TopGun" ReferencedContainer = "container:TopGun.xcodeproj">
         </BuildableReference>
      </BuildableProductRunnable>
   </ProfileAction>
   <AnalyzeAction buildConfiguration = "Debug">
   </AnalyzeAction>
   <ArchiveAction buildConfiguration = "Release" revealArchiveInOrganizer = "YES">
   </ArchiveAction>
</Scheme>
"""

WORKSPACE = """<?xml version="1.0" encoding="UTF-8"?>
<Workspace
   version = "1.0">
   <FileRef
      location = "self:">
   </FileRef>
</Workspace>
"""


def outputs() -> dict[Path, str]:
    pbxproj, scheme = build()
    return {
        PROJECT / "project.pbxproj": pbxproj,
        PROJECT / "project.xcworkspace" / "contents.xcworkspacedata": WORKSPACE,
        PROJECT / "xcshareddata" / "xcschemes" / "TopGun.xcscheme": scheme,
    }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--check", action="store_true", help="fail if the committed project is out of date")
    args = ap.parse_args(argv)
    stale = []
    for path, text in outputs().items():
        current = path.read_text() if path.exists() else None
        if args.check:
            if current != text:
                stale.append(path.relative_to(ROOT))
        elif current != text:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(text)
            print(f"wrote {path.relative_to(ROOT)}")
    if stale:
        print("out of date, run python3 tools/gen_xcodeproj.py:", *map(str, stale), sep="\n  ")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
