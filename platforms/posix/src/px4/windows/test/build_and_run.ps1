# Builds and runs the POSIX conformance test of the Windows POSIX layer.
#
# The test is compiled together with the layer's sources (io.cpp, process.cpp,
# pthread.cpp, time.cpp) with the compile and link flags of the px4 build.
# Run it in a PowerShell with the build environment loaded:
#
#   PS> . Tools\setup\windows\px4_windows.ps1 env
#   PS> platforms\posix\src\px4\windows\test\build_and_run.ps1 [-OutDir <dir>] [-NoLoad] [-NoRun]
#
# -NoLoad skips the second run of the timing tests with every CPU busy.

param(
	[string]$OutDir = '',
	[switch]$NoLoad,
	[switch]$NoRun
)

$ErrorActionPreference = 'Stop'
$layer = Split-Path -Parent $PSScriptRoot
$repo = (Resolve-Path (Join-Path $layer '..\..\..\..\..')).Path
if (-not $OutDir) { $OutDir = Join-Path $repo 'build\px4_windows_test' }
New-Item -ItemType Directory -Force $OutDir | Out-Null

$clang = (Get-Command clang++ -ErrorAction SilentlyContinue).Source
if (-not $clang) { throw 'clang++ not found: load the build environment (Tools\setup\windows\px4_windows.ps1 env)' }

$flags = @(
	'-std=gnu++17', '-O2', '-DNDEBUG', '-g', '-Xclang', '-gcodeview',
	'-D_DLL', '-D_MT', '-Xclang', '--dependent-lib=msvcrt',
	'-D__PX4_POSIX', '-D__PX4_WINDOWS', '-DNOGDI', '-DNOMINMAX', '-DWIN32_LEAN_AND_MEAN',
	'-D_CRT_NONSTDC_NO_WARNINGS', '-D_CRT_SECURE_NO_WARNINGS', '-D_USE_MATH_DEFINES',
	'-D_WIN32_WINNT=0x0A00', '-D_WINSOCK_DEPRECATED_NO_WARNINGS',
	'-isystem', (Join-Path $layer 'include'), '-I', (Join-Path $repo 'src\include'), '-include', 'visibility.h',
	'-fdata-sections', '-ffunction-sections', '-fno-strict-aliasing', '-fvisibility=hidden',
	'-Wall', '-Wextra', '-Werror', '-Warray-bounds', '-Wcast-align', '-Wdisabled-optimization', '-Wdouble-promotion',
	'-Wfatal-errors', '-Wfloat-equal', '-Wformat-security', '-Winit-self', '-Wpointer-arith', '-Wshadow',
	'-Wuninitialized', '-Wunknown-pragmas', '-Wunused-variable', '-Wno-missing-field-initializers',
	'-Wno-unused-parameter', '-Wno-unknown-warning-option', '-Wno-pointer-to-int-cast', '-Wno-int-to-pointer-cast',
	'-Wno-int-to-void-pointer-cast', '-Wno-void-pointer-to-int-cast'
)

$sources = @(
	(Join-Path $layer 'io.cpp'), (Join-Path $layer 'process.cpp'), (Join-Path $layer 'pthread.cpp'),
	(Join-Path $layer 'time.cpp'), (Join-Path $PSScriptRoot 'px4_windows_test.cpp')
)
$objects = @()
foreach ($source in $sources) {
	$object = Join-Path $OutDir ([IO.Path]::GetFileNameWithoutExtension($source) + '.obj')
	& $clang @flags -c $source -o $object
	if ($LASTEXITCODE -ne 0) { throw "compiling $source failed" }
	$objects += $object
}

# the link flags of px4.exe: pointers must stay below 2 GiB (see ioctl() in io.cpp), and
# px4.manifest makes UTF-8 the code page
$exe = Join-Path $OutDir 'px4_windows_test.exe'
& $clang -nostartfiles -nostdlib -fuse-ld=lld -D_DLL -D_MT -Xclang --dependent-lib=msvcrt @objects -o $exe `
	-Xlinker /subsystem:console -Xlinker /LARGEADDRESSAWARE:NO -Xlinker /HIGHENTROPYVA:NO -Xlinker /BASE:0x400000 `
	-Xlinker /MANIFEST:EMBED -Xlinker "/MANIFESTINPUT:$(Join-Path $layer 'px4.manifest')" `
	-lws2_32 -liphlpapi -lwinmm -ldbghelp -lkernel32 -luser32 -ladvapi32 -lshell32 -loldnames
if ($LASTEXITCODE -ne 0) { throw 'linking failed' }

if ($NoRun) { return }
Push-Location $OutDir
try {
	if ($NoLoad) { & $exe --no-load } else { & $exe }
	$code = $LASTEXITCODE
} finally {
	Pop-Location
}
exit $code
