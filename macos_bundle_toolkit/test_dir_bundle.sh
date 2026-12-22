#!/bin/bash
# Exercise dyld resolution with real Mach-O inputs on the macOS packaging host.
set -euo pipefail
packager="$(cd "$(dirname "$0")" && pwd)/create_dir_bundle.sh"
fixture=$(mktemp -d)
trap 'rm -rf "$fixture"' EXIT
cd "$fixture"
mkdir -p build/bin first second real
native=$(uname -m)
case "$native" in
    arm64) other=x86_64 ;;
    x86_64) other=arm64 ;;
esac

cat > app.c <<'EOF'
#include <stdio.h>
#ifdef OPTIONAL
extern int answer(void) __attribute__((weak_import));
int main(void) { printf("%d\n", answer ? answer() : 0); }
#else
extern int answer(void);
int main(void) { printf("%d\n", answer()); }
#endif
EOF
make_library() {
    echo "int answer(void) { return $3; }" > lib.c
    clang -arch "$1" -dynamiclib lib.c -Wl,-install_name,@rpath/libanswer.dylib -o "$2/libanswer.dylib"
}
pack() { bash "$packager" > package.log 2>&1 || { cat package.log >&2; return 1; }; }
expect_pack_error() {
    if bash "$packager" > package.log 2>&1; then
        echo "Expected failure: $1" >&2
        return 1
    fi
    grep -F "$1" package.log
    [[ ! -e build/HDMapping ]]
}

expect_pack_error 'No executables'

make_library "$other" first 1
make_library "$native" second 2
# The wrapper can find libanswer only through the executable's runpaths.
echo 'extern int answer(void); int wrapped(void) { return answer(); }' > wrapper.c
clang -arch "$native" -dynamiclib wrapper.c second/libanswer.dylib -Wl,-install_name,@rpath/libwrapper.dylib \
    -Wl,-headerpad_max_install_names -o second/libwrapper.dylib
# Both runpaths are relative to the real executable, reached through a symlink.
clang -arch "$native" -Danswer=wrapped app.c second/libwrapper.dylib -Wl,-rpath,@loader_path/../first \
    -Wl,-rpath,@executable_path/../second -Wl,-headerpad_max_install_names -o real/a
ln -s ../../real/a build/bin/a
[[ $(build/bin/a) == 2 ]]
pack
lipo build/HDMapping/lib/libanswer.dylib -verify_arch "$native"
[[ $(build/HDMapping/bin/a) == 2 ]]

# A checkout missing uv.lock must fail before removing the previous bundle.
mkdir -p incomplete/macos_bundle_toolkit
cp "$packager" "${packager%/*}/bundle_macho.py" incomplete/macos_bundle_toolkit/
cp "${packager%/*}/../"{pyproject.toml,.python-version} incomplete/
if bash incomplete/macos_bundle_toolkit/create_dir_bundle.sh > package.log 2>&1; then exit 1; fi
grep -F 'uv.lock' package.log
[[ -x build/HDMapping/bin/a && $(build/HDMapping/bin/a) == 2 ]] || {
    echo "Missing or broken previous bundle after uv setup failed" >&2
    exit 1
}

mkdir tools
ln -s /usr/bin/false tools/create-dmg
echo previous > build/HDMapping.dmg
if PATH="$PWD/tools:$PATH" bash "${packager%/*}/create_dir_bundle_dmg.sh" > package.log 2>&1; then exit 1; fi
[[ $(cat build/HDMapping.dmg) == previous ]]

# The same CPU is used for different Apple platforms.
vtool -set-build-version iossim 14.0 14.0 -replace -output first/libanswer.dylib second/libanswer.dylib
codesign --force --sign - first/libanswer.dylib
[[ $(build/bin/a) == 2 ]]
pack
[[ $(build/HDMapping/bin/a) == 2 ]]
echo 'not a Mach-O' > first/libanswer.dylib
pack
[[ $(build/HDMapping/bin/a) == 2 ]]

# System libraries can exist only in the dyld shared cache.
echo '#include <zlib.h>
int main(void) { return !zlibVersion(); }' > z.c
clang z.c -lz -Wl,-rpath,/usr/lib -Wl,-headerpad_max_install_names -o build/bin/z
install_name_tool -change /usr/lib/libz.1.dylib @rpath/libz.1.dylib build/bin/z
codesign --force --sign - build/bin/z
build/bin/z
pack
otool -L build/HDMapping/bin/z | grep -F '/usr/lib/libz.1.dylib'
build/HDMapping/bin/z

make_library "$native" first 1
clang -arch "$native" app.c second/libanswer.dylib -Wl,-rpath,@loader_path/../../second \
    -Wl,-headerpad_max_install_names -o build/bin/b
[[ $(build/bin/a) == 1 && $(build/bin/b) == 2 ]]
expect_pack_error 'Conflicting sources for libanswer.dylib'

mv build/bin/a a.required
mv build/bin/b b.required
clang -arch "$native" -DOPTIONAL app.c -Xlinker -weak_library -Xlinker second/libanswer.dylib \
    -Wl,-rpath,@loader_path/../../second -Wl,-headerpad_max_install_names -o build/bin/optional
pack
[[ $(build/HDMapping/bin/optional) == 2 ]]
mv second/libanswer.dylib second/disabled
[[ $(build/bin/optional) == 0 ]]
pack
[[ $(build/HDMapping/bin/optional) == 0 ]]
otool -L build/HDMapping/bin/optional | grep -F '@executable_path/../lib/libanswer.dylib'
mv a.required build/bin/a
pack
[[ $(build/HDMapping/bin/optional) == 0 && $(build/HDMapping/bin/a) == 1 ]]
mv b.required build/bin/b
expect_pack_error 'Cannot resolve @rpath/libanswer.dylib'

# Only the other architecture of the universal executable finds the weak import.
mv build/bin/b b.required
make_library "$other" second 3
clang -arch "$other" -DOPTIONAL app.c -Wl,-weak_library,second/libanswer.dylib \
    -Wl,-rpath,@loader_path/../../first -Wl,-headerpad_max_install_names -o optional.other
lipo -create first/libanswer.dylib second/libanswer.dylib -output libanswer.universal
mv libanswer.universal first/libanswer.dylib
mv build/bin/optional optional.native
lipo -create optional.native optional.other -output build/bin/optional
pack
[[ $(build/HDMapping/bin/optional) == 0 && $(build/HDMapping/bin/a) == 1 ]]
otool -arch "$other" -L build/HDMapping/bin/optional | grep -F '@executable_path/../lib/libanswer.dylib'
lipo build/HDMapping/lib/libanswer.dylib -verify_arch "$other"

# A third-party library on the writable Data volume must travel with the bundle.
data_lib="/System/Volumes/Data$(pwd -P)/libdata.dylib"
echo 'int answer(void) { return 42; }' | clang -x c - -dynamiclib -Wl,-install_name,"$data_lib" -o libdata.dylib
clang app.c libdata.dylib -Wl,-headerpad_max_install_names -o build/bin/data
[[ $(build/bin/data) == 42 ]]
pack
otool -L build/HDMapping/bin/data | grep -F '@executable_path/../lib/libdata.dylib'
mv libdata.dylib original.dylib
[[ $(build/HDMapping/bin/data) == 42 ]]
