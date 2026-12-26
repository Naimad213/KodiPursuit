#!/usr/bin/env bash
set -euo pipefail

PUBLIC_DIR="${1:?usage: scripts/publish-binary.sh <path to a clone of the public KodiPursuit-maven repo>}"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
TEMPLATES="TeamCode/src/main/java/org/firstinspires/ftc/teamcode/templates"
cd "$ROOT"

./gradlew :TeamCode:clean :TeamCode:assembleRelease :TeamCode:publishReleasePublicationToKodiRepository

VERSION="$(grep -o "version = '[^']*'" TeamCode/build.gradle | head -1 | cut -d"'" -f2)"
mkdir -p "$PUBLIC_DIR/maven" "$PUBLIC_DIR/templates" "$PUBLIC_DIR/docs" release-mappings
cp -r TeamCode/build/maven/. "$PUBLIC_DIR/maven/"
cp "$TEMPLATES"/*.java "$PUBLIC_DIR/templates/"
cp docs/CHAINING.md docs/lookahead.svg "$PUBLIC_DIR/docs/"
awk '/^## Developing/{skip=1} /^## Credits/{skip=0} !skip' README.md \
  | sed "s#TeamCode/src/main/java/org/firstinspires/ftc/teamcode/templates/#templates/#g" > "$PUBLIC_DIR/README.md"
cp TeamCode/build/outputs/mapping/release/mapping.txt "release-mappings/$VERSION.txt"

echo "Published $VERSION into $PUBLIC_DIR. Commit and push that repo (it is public: check 'git status' there first)."
echo "release-mappings/$VERSION.txt stays in THIS private repo; it turns obfuscated stack traces back into readable ones."
