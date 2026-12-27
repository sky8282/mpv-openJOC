#!/usr/bin/env bash
set -euo pipefail

RAW_ARCH="${1:-$(uname -m)}"
case "$RAW_ARCH" in
    x86_64|amd64)
        ARCH="x86_64"
        RUST_TARGET="x86_64-unknown-linux-gnu"
        ;;
    aarch64|arm64)
        ARCH="aarch64"
        RUST_TARGET="aarch64-unknown-linux-gnu"
        ;;
    *)
        echo "错误: 不支持的架构 '$RAW_ARCH'（仅支持 x86_64 或 aarch64/arm64）" >&2
        exit 1
        ;;
esac

MPV_SRC="$(cd "${2:-$PWD}" && pwd)"
OUT_DIR="${3:-$MPV_SRC/dist}"
OUT_BIN="$OUT_DIR/mpv"
LIBPLACEBO_REF="${LIBPLACEBO_REF:-}"

WORK_DIR="/tmp/mpv-static-build-$ARCH"
PREFIX="/tmp/mpv-static-prefix-$ARCH"
JOBS="$(nproc)"

export CC="gcc"
export CXX="g++"
export CFLAGS="-O2 -fPIC -I$PREFIX/include"
export CXXFLAGS="-O2 -fPIC -I$PREFIX/include"
export LDFLAGS="-L$PREFIX/lib"

# 编译所有静态依赖阶段仅搜索 PREFIX 内的 pkgconfig，避免意外链接宿主动态库
unset PKG_CONFIG_PATH LIBRARY_PATH CPATH C_INCLUDE_PATH CPLUS_INCLUDE_PATH CPPFLAGS
export PKG_CONFIG_LIBDIR="$PREFIX/lib/pkgconfig"

if [ ! -f "$MPV_SRC/meson.build" ]; then
    echo "错误: 找不到 $MPV_SRC/meson.build" >&2
    exit 1
fi
if ! grep -q "joc_native" "$MPV_SRC/meson.build"; then
    echo "错误: $MPV_SRC/meson.build 中尚未将 'joc_core' 修改为 'joc_native'" >&2
    exit 1
fi
if [ ! -f "$MPV_SRC/audio/decode/joc_native.h" ]; then
    if [ -f "$MPV_SRC/crates/joc-native/include/joc_native.h" ]; then
        cp "$MPV_SRC/crates/joc-native/include/joc_native.h" "$MPV_SRC/audio/decode/joc_native.h"
    else
        echo "错误: 缺少 $MPV_SRC/audio/decode/joc_native.h" >&2
        exit 1
    fi
fi
if [ ! -f "$MPV_SRC/audio/decode/ac4_native.h" ] || ! grep -q "ac4_open_v2" "$MPV_SRC/audio/decode/ac4_native.h"; then
    echo "错误: 缺少新版 $MPV_SRC/audio/decode/ac4_native.h（未找到 ac4_open_v2 声明）" >&2
    exit 1
fi

mkdir -p "$WORK_DIR/src" "$PREFIX/lib/pkgconfig" "$PREFIX/include" "$OUT_DIR"
rm -f "$OUT_BIN"

# 0. 编译 Rust 静态库 joc-native
echo "=== 编译 Rust 静态库 libjoc_native.a ($RUST_TARGET) ==="
(
    cd "$MPV_SRC/crates/joc-native"
    cargo build --release --target "$RUST_TARGET"
)
JOC_LIB="$MPV_SRC/crates/joc-native/target/$RUST_TARGET/release/libjoc_native.a"
if [ ! -f "$JOC_LIB" ]; then
    echo "错误: 未生成 $JOC_LIB" >&2
    exit 1
fi
cp "$JOC_LIB" "$PREFIX/lib/libjoc_native.a"

download_and_extract() {
    local name="$1"
    local url="$2"
    local dir="$3"
    local ext="${4:-tar.xz}"
    if [ $# -ge 4 ]; then
        shift 4
    else
        shift $#
    fi
    if [ ! -d "$WORK_DIR/src/$dir" ]; then
        local archive="$WORK_DIR/src/$name.$ext"
        local urls=("$url")
        while [ $# -gt 0 ]; do
            urls+=("$1")
            shift
        done
        local ok=0
        for u in "${urls[@]}"; do
            echo "=== 下载 $name: $u ==="
            if curl -fL --connect-timeout 20 --max-time 180 --retry 2 --retry-delay 5 "$u" -o "$archive" \
                && tar -xf "$archive" -C "$WORK_DIR/src"; then
                ok=1
                break
            fi
            echo "警告: 下载或解压失败，切换下一个镜像..." >&2
            rm -rf "$archive" "$WORK_DIR/src/$dir"
        done
        if [ "$ok" -ne 1 ]; then
            echo "错误: $name 所有下载源均失败" >&2
            exit 1
        fi
    fi
}

# 1. zlib 1.3.1 (static)
if [ ! -f "$PREFIX/lib/libz.a" ]; then
    download_and_extract "zlib" \
        "https://github.com/madler/zlib/releases/download/v1.3.1/zlib-1.3.1.tar.xz" \
        "zlib-1.3.1"
    echo "=== 编译静态 zlib ==="
    cd "$WORK_DIR/src/zlib-1.3.1"
    ./configure --prefix="$PREFIX" --static
    make -j"$JOBS"
    make install
fi

# 2. OpenSSL 3.3.2 (static, 提供 FFmpeg HTTPS 支持且避免 libssl.so 版本冲突)
if [ ! -f "$PREFIX/lib/libssl.a" ]; then
    download_and_extract "openssl" \
        "https://github.com/openssl/openssl/releases/download/openssl-3.3.2/openssl-3.3.2.tar.gz" \
        "openssl-3.3.2" "tar.gz"
    echo "=== 编译静态 OpenSSL 3.3.2 ==="
    cd "$WORK_DIR/src/openssl-3.3.2"
    ./config no-shared no-tests --prefix="$PREFIX" --libdir=lib
    make -j"$JOBS" build_libs
    make install_dev
fi

# 3. FreeType 2.13.3 (static)
if [ ! -f "$PREFIX/lib/libfreetype.a" ]; then
    download_and_extract "freetype" \
        "https://download-mirror.savannah.gnu.org/releases/freetype/freetype-2.13.3.tar.xz" \
        "freetype-2.13.3" "tar.xz" \
        "https://sourceforge.net/projects/freetype/files/freetype2/2.13.3/freetype-2.13.3.tar.xz/download" \
        "https://download.savannah.gnu.org/releases/freetype/freetype-2.13.3.tar.xz"
    echo "=== 编译静态 FreeType ==="
    cd "$WORK_DIR/src/freetype-2.13.3"
    ./configure \
        --prefix="$PREFIX" \
        --enable-static --disable-shared \
        --with-zlib=internal \
        --with-bzip2=no \
        --with-png=no \
        --with-harfbuzz=no \
        --with-brotli=no
    make -j"$JOBS"
    make install
fi

# 4. FriBidi 1.0.16 (static)
if [ ! -f "$PREFIX/lib/libfribidi.a" ]; then
    download_and_extract "fribidi" \
        "https://github.com/fribidi/fribidi/releases/download/v1.0.16/fribidi-1.0.16.tar.xz" \
        "fribidi-1.0.16"
    echo "=== 编译静态 FriBidi ==="
    cd "$WORK_DIR/src/fribidi-1.0.16"
    ./configure \
        --prefix="$PREFIX" \
        --enable-static --disable-shared \
        --disable-docs
    make -j"$JOBS"
    make install
fi

# 5. HarfBuzz 10.1.0 (static)
if [ ! -f "$PREFIX/lib/libharfbuzz.a" ]; then
    if [ ! -d "$WORK_DIR/src/harfbuzz" ]; then
        echo "=== 克隆 HarfBuzz 10.1.0 ==="
        git clone --depth=1 --branch 10.1.0 https://github.com/harfbuzz/harfbuzz.git "$WORK_DIR/src/harfbuzz"
    fi
    echo "=== 编译静态 HarfBuzz ==="
    cd "$WORK_DIR/src/harfbuzz"
    rm -rf build-static
    meson setup build-static \
        --prefix="$PREFIX" \
        --libdir=lib \
        --default-library=static \
        --buildtype=release \
        --auto-features=disabled \
        -Dfreetype=enabled \
        -Dtests=disabled \
        -Ddocs=disabled \
        -Dutilities=disabled
    ninja -C build-static -j"$JOBS" install
fi

# 6. libass 0.17.3 (static)
if [ ! -f "$PREFIX/lib/libass.a" ]; then
    download_and_extract "libass" \
        "https://github.com/libass/libass/releases/download/0.17.3/libass-0.17.3.tar.xz" \
        "libass-0.17.3"
    echo "=== 编译静态 libass ==="
    cd "$WORK_DIR/src/libass-0.17.3"
    ./configure \
        --prefix="$PREFIX" \
        --enable-static --disable-shared \
        --disable-fontconfig \
        --disable-require-system-font-provider \
        --disable-libunibreak \
        --disable-asm
    make -j"$JOBS"
    make install
fi

# 7. libplacebo (static)
if [ ! -f "$PREFIX/lib/libplacebo.a" ]; then
    if [ ! -d "$WORK_DIR/src/libplacebo" ]; then
        echo "=== 克隆 libplacebo ==="
        if [ -n "$LIBPLACEBO_REF" ]; then
            git clone --depth=1 --recursive --branch "$LIBPLACEBO_REF" https://github.com/haasn/libplacebo.git "$WORK_DIR/src/libplacebo"
        else
            git clone --depth=1 --recursive https://github.com/haasn/libplacebo.git "$WORK_DIR/src/libplacebo"
        fi
    fi
    echo "=== 编译静态 libplacebo ==="
    cd "$WORK_DIR/src/libplacebo"
    rm -rf build-static
    meson setup build-static \
        --prefix="$PREFIX" \
        --libdir=lib \
        --default-library=static \
        --buildtype=release \
        --auto-features=disabled \
        -Ddemos=false \
        -Dtests=false \
        -Dbench=false \
        -Dfuzz=false
    ninja -C build-static -j"$JOBS" install
fi

# 8. FFmpeg 7.1.1 (static)
if [ ! -f "$PREFIX/lib/libavcodec.a" ]; then
    if [ ! -d "$WORK_DIR/src/ffmpeg-7.1.1" ]; then
        echo "=== 克隆 FFmpeg 7.1.1 ==="
        git clone --depth=1 --branch n7.1.1 https://github.com/FFmpeg/FFmpeg.git "$WORK_DIR/src/ffmpeg-7.1.1"
    fi
    echo "=== 编译静态 FFmpeg 7.1.1 ($ARCH) ==="
    cd "$WORK_DIR/src/ffmpeg-7.1.1"
    ./configure \
        --prefix="$PREFIX" \
        --arch="$ARCH" \
        --enable-static \
        --disable-shared \
        --disable-programs \
        --disable-doc \
        --disable-debug \
        --disable-autodetect \
        --enable-pthreads \
        --enable-zlib \
        --enable-iconv \
        --enable-version3 \
        --enable-openssl \
        --enable-pic \
        --pkg-config-flags="--static" \
        --extra-cflags="-I$PREFIX/include" \
        --extra-ldflags="-L$PREFIX/lib"
    make -j"$JOBS"
    make install
fi

# 9. Lua 5.2.4 (static)
if [ ! -f "$PREFIX/lib/liblua.a" ]; then
    download_and_extract "lua-5.2.4" \
        "https://www.lua.org/ftp/lua-5.2.4.tar.gz" \
        "lua-5.2.4" "tar.gz"
    echo "=== 编译静态 Lua 5.2.4 ==="
    cd "$WORK_DIR/src/lua-5.2.4"
    make -C src clean
    make -C src liblua.a CC="gcc" SYSCFLAGS="-DLUA_USE_LINUX" MYCFLAGS="$CFLAGS" -j"$JOBS"
    mkdir -p "$PREFIX/include/lua52"
    cp src/lua.h src/luaconf.h src/lualib.h src/lauxlib.h "$PREFIX/include/lua52/"
    cp src/liblua.a "$PREFIX/lib/liblua.a"
    cat > "$PREFIX/lib/pkgconfig/lua52.pc" <<EOF
prefix=$PREFIX
exec_prefix=\${prefix}
libdir=\${exec_prefix}/lib
includedir=\${prefix}/include/lua52

Name: Lua
Description: An Extensible Extension Language
Version: 5.2.4
Libs: -L\${libdir} -llua -lm -ldl
Cflags: -I\${includedir}
EOF
fi

find "$PREFIX/lib" \( -name "*.so" -o -name "*.so.*" \) -delete

# 10. 编译便携静态媒体库版 mpv（系统音频/显示库动态链接，媒体与空间库全静态）
echo "=== 编译 Linux mpv ($ARCH) ==="
MPV_BUILD="$WORK_DIR/mpv-build-static"
rm -rf "$MPV_BUILD"

JOC_EXTRA_ARGS=()
OPT_FILE="$MPV_SRC/meson.options"
[ ! -f "$OPT_FILE" ] && OPT_FILE="$MPV_SRC/meson_options.txt"
if [ -f "$OPT_FILE" ] && grep -Eq "option\('joc'" "$OPT_FILE"; then
    JOC_EXTRA_ARGS+=("-Djoc=enabled")
fi

MULTIARCH="$(dpkg-architecture -qDEB_HOST_MULTIARCH 2>/dev/null || echo "${ARCH}-linux-gnu")"
OVERRIDE_PC_DIR="$WORK_DIR/override-pkgconfig"
mkdir -p "$OVERRIDE_PC_DIR"
XPRESENT_A="/usr/lib/${MULTIARCH}/libXpresent.a"
if [ ! -f "$XPRESENT_A" ]; then
    echo "错误: 未找到静态库 $XPRESENT_A" >&2
    exit 1
fi
XPRESENT_VER="$(PKG_CONFIG_LIBDIR="/usr/lib/${MULTIARCH}/pkgconfig:/usr/share/pkgconfig" pkg-config --modversion xpresent 2>/dev/null || echo "1.0.0")"
cat > "$OVERRIDE_PC_DIR/xpresent.pc" <<EOF
prefix=/usr
exec_prefix=\${prefix}
libdir=/usr/lib/${MULTIARCH}
includedir=\${prefix}/include

Name: Xpresent
Description: X Present Library (static)
Version: ${XPRESENT_VER}
Libs: ${XPRESENT_A} -lXext -lX11
Cflags: -I\${includedir}
EOF
export PKG_CONFIG_LIBDIR="$OVERRIDE_PC_DIR:$PREFIX/lib/pkgconfig:/usr/lib/${MULTIARCH}/pkgconfig:/usr/share/pkgconfig"

REAL_PKG_CONFIG="$(command -v pkg-config)"
cat > "$WORK_DIR/pkg-config-hybrid" <<EOF
#!/bin/sh
use_static=0
for arg in "\$@"; do
    case "\$arg" in
        libavcodec*|libavfilter*|libavformat*|libavutil*|libswresample*|libswscale*|libplacebo*|libass*|harfbuzz*|fribidi*|freetype2*|lua52*|zlib*|openssl*|libssl*|libcrypto*)
            use_static=1
            ;;
    esac
done
if [ "\$use_static" = "1" ]; then
    for arg in "\$@"; do
        case "\$arg" in
            --libs|--libs-*|--cflags|--cflags-*)
                exec "$REAL_PKG_CONFIG" --static "\$@"
                ;;
        esac
    done
fi
exec "$REAL_PKG_CONFIG" "\$@"
EOF
chmod +x "$WORK_DIR/pkg-config-hybrid"
export PKG_CONFIG="$WORK_DIR/pkg-config-hybrid"
export LDFLAGS="-L$PREFIX/lib -lstdc++"

meson setup "$MPV_BUILD" "$MPV_SRC" \
    --buildtype=release \
    --auto-features=disabled \
    -Dstrip=true \
    -Dcplayer=true \
    -Dlibmpv=false \
    -Dalsa=enabled \
    -Dpulse=enabled \
    -Dx11=enabled \
    -Dgl=enabled \
    -Dgl-x11=enabled \
    -Dlua=lua52 \
    -Diconv=enabled \
    -Dzlib=enabled \
    -Djoc-core-dir="$PREFIX/lib" \
    ${JOC_EXTRA_ARGS[@]+"${JOC_EXTRA_ARGS[@]}"}

ninja -C "$MPV_BUILD" -j"$JOBS"

cp "$MPV_BUILD/mpv" "$OUT_BIN"
chmod +x "$OUT_BIN"

echo ""
echo "========================================"
echo "Linux mpv 已生成: $OUT_BIN"
ls -lh "$OUT_BIN"
file "$OUT_BIN"

echo "=== 动态库依赖列表 ==="
LDD_OUT=$(ldd "$OUT_BIN")
echo "$LDD_OUT"

echo "=== 验证媒体/空间核心库无动态残留 ==="
BAD_DEPS=$(echo "$LDD_OUT" | grep -E 'lib(avcodec|avformat|avfilter|avutil|swresample|swscale|placebo|ass|harfbuzz|fribidi|freetype|lua|joc_native|ssl|crypto|z|Xpresent|EGL|pipewire-0\.3)\.' || true)
if [ -z "$BAD_DEPS" ]; then
    echo "通过：核心媒体库及 libXpresent 均已静态内置，无 libEGL / libpipewire 动态依赖！"
else
    echo "警告：检测到未静态链接的媒体库："
    echo "$BAD_DEPS"
    exit 1
fi

echo "=== 验证最高 GLIBC 符号版本（应 <= 2.36） ==="
MAX_GLIBC=$(objdump -p "$OUT_BIN" | grep -oE 'GLIBC_[0-9]+\.[0-9]+' | sort -uV | tail -n 1 || true)
echo "最高 GLIBC 依赖: ${MAX_GLIBC:-unknown}"

echo "=== 验证 ad-joc / ad-ac4 选项 ==="
"$OUT_BIN" --list-options | grep ad-joc
"$OUT_BIN" --list-options | grep ad-ac4