#!/usr/bin/env bash
# Runs every automated suite of Gate -1 (blueprint 7.2) locally, in the order of its table, and stops at the
# first failure. A push happens only after this passes (7.13). Run from anywhere inside the repository.
#
#   tools/prepush.sh                  suites 1 to 5
#   TG_DEVICE="iPhone" tools/prepush.sh   also suite 6, xcodebuild test on that attached iPhone (macOS only)
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

step() { printf '\n== %s\n' "$*"; }

if [ ! -f firmware/secrets.ini ]; then
  echo "firmware/secrets.ini is missing: copy firmware/secrets.example.ini and fill it in" >&2
  exit 1
fi

step "1. Firmware core/ logic: pio test -e native"
(cd firmware && pio test -e native)

step "2. Swift package: swift test --package-path ios/TopGunKit"
swift test --package-path ios/TopGunKit

step "3. Python tools: pytest tools/tests"
python3 -m pytest -q tools/tests

step "4. Cross-implementation vectors: covered by suites 1 to 3"

step "5. Firmware compiles: pio run -e split_fc -e split_fc_sd -e split_fc_full -e single_esp32"
(cd firmware && pio run -e split_fc -e split_fc_sd -e split_fc_full -e single_esp32)

if [ "$(uname)" = "Darwin" ] && [ -n "${TG_DEVICE:-}" ]; then
  step "6. App unit tests on ${TG_DEVICE}"
  (cd ios/TopGun && xcodebuild test -project TopGun.xcodeproj -scheme TopGun -destination "platform=iOS,name=${TG_DEVICE}")
else
  step "6. App unit tests: skipped (needs macOS and TG_DEVICE set to the attached iPhone's name)"
fi

printf '\nAll suites passed.\n'
