#Requires -Version 5.1
<#
.SYNOPSIS
Build and run PX4 SITL with Gazebo (gz) natively on Windows, without WSL.

.DESCRIPTION
Windows counterpart of `make px4_sitl gz_x500`.

It loads two environments into the current process:
  - the conda-forge environment from Tools/setup/windows/pixi.toml (Gazebo
    Harmonic, clang, lld, CMake, Ninja, Python and the code generators' modules)
  - the Visual Studio C++ environment (MSVC STL and Windows SDK), which clang's
    x86_64-pc-windows-msvc target compiles and links against
and then configures, builds or runs a CMake target in build/<config>.

Requirements: pixi (https://pixi.sh), Visual Studio 2022 or its Build Tools
with the "Desktop development with C++" workload, and Git for Windows (its
sh.exe runs PX4's POSIX startup scripts).

.EXAMPLE
PS> Tools\setup\windows\px4_windows.ps1 install
Creates the pixi environment (Gazebo, toolchain, Python).

.EXAMPLE
PS> Tools\setup\windows\px4_windows.ps1 build
Configures and builds px4_sitl_windows (PX4 plus the Gazebo plugins).

.EXAMPLE
PS> Tools\setup\windows\px4_windows.ps1 run gz_x500
Builds, starts Gazebo with the default world, spawns the x500 and starts PX4
(the equivalent of `make px4_sitl gz_x500`). Set $env:HEADLESS=1 for no GUI.
Gazebo stops when PX4 exits.

.EXAMPLE
PS> . Tools\setup\windows\px4_windows.ps1 env
Dot-sourced: loads the build environment into the current PowerShell session.
#>
[CmdletBinding()]
param(
	[Parameter(Position = 0)]
	[ValidateSet('install', 'configure', 'build', 'run', 'env')]
	[string]$Command = 'build',

	# CMake target: what to build (build) or the simulation target to run (run),
	# e.g. px4, gz_x500, gz_x500_baylands.
	[Parameter(Position = 1)]
	[string]$Target,

	# PX4 build configuration: px4_sitl_<label>. The windows label is the default
	# SITL configuration without the modules that do not run on Windows yet.
	[string]$Config = 'px4_sitl_windows',

	# Extra arguments for ninja, e.g. -NinjaArgs '-j8','-k0'.
	[string[]]$NinjaArgs = @()
)

$CallerErrorActionPreference = $ErrorActionPreference
$ErrorActionPreference = 'Stop'
$Px4Root = (Resolve-Path (Join-Path $PSScriptRoot '..\..\..')).Path
$Manifest = Join-Path $PSScriptRoot 'pixi.toml'
$BuildDir = Join-Path $Px4Root "build\$Config"

function Get-PixiExe {
	if ($env:PIXI_EXE -and (Test-Path $env:PIXI_EXE)) { return $env:PIXI_EXE }
	$cmd = Get-Command pixi -ErrorAction SilentlyContinue
	if ($cmd) { return $cmd.Source }
	$default = Join-Path $env:USERPROFILE '.pixi\bin\pixi.exe'
	if (Test-Path $default) { return $default }
	throw 'pixi was not found. Install it from https://pixi.sh or set PIXI_EXE to pixi.exe.'
}

function Invoke-Pixi([string[]]$Arguments, [switch]$Capture) {
	# Started through .NET rather than the call operator: PowerShell cannot pass
	# an environment variable whose value is empty, and that is what pixi needs.
	$psi = New-Object System.Diagnostics.ProcessStartInfo
	$psi.FileName = Get-PixiExe
	$psi.Arguments = ($Arguments | ForEach-Object {
			if ($_ -match '[\s"]') { '"' + ($_ -replace '"', '\"') + '"' } else { $_ }
		}) -join ' '
	$psi.UseShellExecute = $false
	if ($null -eq [Environment]::GetEnvironmentVariable('CONDA_OVERRIDE_CUDA')) {
		# conda-forge's ffmpeg (needed by gz-common) declares __cuda >=12.8, and
		# pixi then refuses machines whose NVIDIA driver reports an older CUDA.
		# Nothing here uses CUDA: an empty override means "no CUDA".
		$psi.EnvironmentVariables['CONDA_OVERRIDE_CUDA'] = ''
	}
	if ($Capture) { $psi.RedirectStandardOutput = $true }
	$p = [System.Diagnostics.Process]::Start($psi)
	$out = $null
	if ($Capture) { $out = $p.StandardOutput.ReadToEnd() }
	$p.WaitForExit()
	if ($p.ExitCode -ne 0) { throw "pixi $($Arguments -join ' ') failed (exit code $($p.ExitCode))" }
	return $out
}

function Import-VsEnvironment {
	if ($env:VCToolsInstallDir -and $env:WindowsSdkDir) { return } # already a VS developer shell
	$vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio\Installer\vswhere.exe'
	$vs = $null
	if (Test-Path $vswhere) {
		$vs = & $vswhere -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
	}
	if (-not $vs) {
		throw 'Visual Studio 2022 (or Build Tools) with the "Desktop development with C++" workload is required.'
	}
	$vcvars = Join-Path $vs 'VC\Auxiliary\Build\vcvars64.bat'
	$lines = & cmd.exe /d /c "`"$vcvars`" >nul 2>&1 && set"
	if ($LASTEXITCODE -ne 0) { throw "$vcvars failed" }
	foreach ($line in $lines) {
		if ($line -match '^([^=]+)=(.*)$') { Set-Item -Path "Env:$($Matches[1])" -Value $Matches[2] }
	}
}

function Import-PixiEnvironment {
	$prefix = Join-Path $PSScriptRoot '.pixi\envs\default'
	if (-not (Test-Path (Join-Path $prefix 'conda-meta'))) {
		Write-Host 'Creating the pixi environment (first run)...'
		Invoke-Pixi @('install', '--manifest-path', $Manifest)
	}
	$hook = Invoke-Pixi @('shell-hook', '--shell', 'powershell', '--manifest-path', $Manifest) -Capture
	# Keep the environment, not the prompt customisation.
	$hook = ($hook -split "`r?`n" | Where-Object { $_ -notmatch 'prompt' }) -join "`n"
	Invoke-Expression $hook
	# Set only by the packages' cmd.exe activation scripts, which the PowerShell hook skips.
	$env:OGRE_RESOURCE_PATH = Join-Path $env:CONDA_PREFIX 'Library\bin'
	$env:OGRE2_RESOURCE_PATH = Join-Path $env:CONDA_PREFIX 'Library\bin\OGRE-Next'
	$sdf = Get-ChildItem (Join-Path $env:CONDA_PREFIX 'Library\share') -Directory -Filter 'sdformat*' -ErrorAction SilentlyContinue |
		Sort-Object Name | Select-Object -Last 1
	if ($sdf) { $env:SDF_PATH = $sdf.FullName }
	# PX4's code generators read and write UTF-8 files without naming the
	# encoding, which on Windows would otherwise be the ANSI code page.
	$env:PYTHONUTF8 = '1'
	# gz-msgs reads the descriptor set it installs (share\gz\protos) in text mode,
	# which on Windows ends at its first Ctrl-Z byte, so every process that loads
	# gz-msgs prints "DynamicFactory(): Unable to parse descriptor set". The set
	# never loads on Windows and nothing here needs it: point gz-msgs at a prefix
	# without it (px4.exe does the same for the processes it starts).
	if (-not $env:GZ_MSGS_INSTALL_PREFIX) { $env:GZ_MSGS_INSTALL_PREFIX = $PSScriptRoot }
}

function Find-PosixShell {
	# PX4 runs etc/init.d-posix/rcS with a POSIX shell; use Git for Windows' sh.exe.
	if ($env:PX4_SH -and (Test-Path $env:PX4_SH)) { return $env:PX4_SH }
	$candidates = @()
	$git = Get-Command git.exe -ErrorAction SilentlyContinue
	if ($git) {
		$gitRoot = Split-Path (Split-Path $git.Source -Parent) -Parent
		$candidates += (Join-Path $gitRoot 'usr\bin\sh.exe'), (Join-Path $gitRoot 'bin\sh.exe')
	}
	$candidates += (Join-Path $env:ProgramFiles 'Git\usr\bin\sh.exe')
	foreach ($c in $candidates) { if (Test-Path $c) { return (Resolve-Path $c).Path } }
	throw 'Git for Windows (sh.exe) was not found. Install it, or set PX4_SH to a POSIX sh.exe.'
}

function Import-BuildEnvironment {
	Import-VsEnvironment
	Import-PixiEnvironment # after VS, so the environment's clang, cmake and ninja come first in PATH
	$env:PX4_SH = Find-PosixShell
}

function Invoke-Configure {
	# Native tools report progress and warnings on stderr, which 'Stop' would turn into errors.
	$ErrorActionPreference = 'Continue'
	if (Test-Path (Join-Path $BuildDir 'build.ninja')) { return }
	$cmakeArgs = @(
		'-S', $Px4Root, '-B', $BuildDir, '-G', 'Ninja',
		"-DCONFIG=$Config",
		'-DCMAKE_C_COMPILER=clang', '-DCMAKE_CXX_COMPILER=clang++', '-DCMAKE_ASM_COMPILER=clang',
		"-DPYTHON_EXECUTABLE=$(Join-Path $env:CONDA_PREFIX 'python.exe')"
	)
	& cmake @cmakeArgs
	if ($LASTEXITCODE -ne 0) { throw 'CMake configure failed' }
}

function Get-BuildArguments([string]$BuildTarget) {
	$buildArgs = @('--build', $BuildDir)
	if ($BuildTarget) { $buildArgs += @('--target', $BuildTarget) }
	if ($NinjaArgs.Count -gt 0) { $buildArgs += @('--') + $NinjaArgs }
	return $buildArgs
}

function Invoke-Build([string]$BuildTarget) {
	$ErrorActionPreference = 'Continue'
	Invoke-Configure
	$buildArgs = Get-BuildArguments $BuildTarget
	& cmake @buildArgs
	if ($LASTEXITCODE -ne 0) { throw "Build of '$BuildTarget' failed" }
}

function New-KillOnCloseJob {
	# A Windows job object whose processes all end when its handle is closed.
	if (-not ('Px4Windows.KillOnCloseJob' -as [type])) {
		Add-Type -TypeDefinition @'
using System;
using System.Runtime.InteropServices;

namespace Px4Windows
{
	public static class KillOnCloseJob
	{
		[StructLayout(LayoutKind.Sequential)]
		struct BasicLimitInformation
		{
			public long PerProcessUserTimeLimit;
			public long PerJobUserTimeLimit;
			public uint LimitFlags;
			public UIntPtr MinimumWorkingSetSize;
			public UIntPtr MaximumWorkingSetSize;
			public uint ActiveProcessLimit;
			public UIntPtr Affinity;
			public uint PriorityClass;
			public uint SchedulingClass;
		}

		[StructLayout(LayoutKind.Sequential)]
		struct ExtendedLimitInformation
		{
			public BasicLimitInformation BasicLimitInformation;
			public ulong ReadOperationCount, WriteOperationCount, OtherOperationCount;
			public ulong ReadTransferCount, WriteTransferCount, OtherTransferCount;
			public UIntPtr ProcessMemoryLimit;
			public UIntPtr JobMemoryLimit;
			public UIntPtr PeakProcessMemoryUsed;
			public UIntPtr PeakJobMemoryUsed;
		}

		const int JobObjectExtendedLimitInformation = 9;
		const uint JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE = 0x2000;

		[DllImport("kernel32.dll", SetLastError = true, CharSet = CharSet.Unicode)]
		static extern IntPtr CreateJobObject(IntPtr attributes, string name);

		[DllImport("kernel32.dll", SetLastError = true)]
		static extern bool SetInformationJobObject(IntPtr job, int infoClass, ref ExtendedLimitInformation info, int length);

		[DllImport("kernel32.dll", SetLastError = true)]
		public static extern bool AssignProcessToJobObject(IntPtr job, IntPtr process);

		[DllImport("kernel32.dll", SetLastError = true)]
		public static extern bool CloseHandle(IntPtr handle);

		public static IntPtr Create()
		{
			IntPtr job = CreateJobObject(IntPtr.Zero, null);
			if (job == IntPtr.Zero) { return IntPtr.Zero; }
			var info = new ExtendedLimitInformation();
			info.BasicLimitInformation.LimitFlags = JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE;
			if (!SetInformationJobObject(job, JobObjectExtendedLimitInformation, ref info, Marshal.SizeOf(info)))
			{
				CloseHandle(job);
				return IntPtr.Zero;
			}
			return job;
		}
	}
}
'@
	}
	return [Px4Windows.KillOnCloseJob]::Create()
}

function Invoke-Run([string]$RunTarget) {
	# Like Invoke-Build, but the target (it builds PX4 and the Gazebo plugins,
	# then runs PX4) runs in a job object that is closed when the run ends.
	# px4.exe already ends what its startup script started in the background
	# (the Gazebo server and GUI) when it exits; this job also covers a run that
	# fails before px4.exe gets that far (on Linux, Ctrl+C reaches the whole
	# process group instead).
	$ErrorActionPreference = 'Continue'
	Invoke-Configure
	$job = New-KillOnCloseJob
	$psi = New-Object System.Diagnostics.ProcessStartInfo
	$psi.FileName = (Get-Command cmake.exe).Source
	$psi.Arguments = (Get-BuildArguments $RunTarget | ForEach-Object {
			if ($_ -match '[\s"]') { '"' + ($_ -replace '"', '\"') + '"' } else { $_ }
		}) -join ' '
	$psi.UseShellExecute = $false # same console: PX4's shell (pxh) stays interactive
	$p = [System.Diagnostics.Process]::Start($psi)
	if ($job -eq [IntPtr]::Zero -or -not [Px4Windows.KillOnCloseJob]::AssignProcessToJobObject($job, $p.Handle)) {
		Write-Warning 'Could not put the run in a job object: if PX4 fails to start, stop the Gazebo processes (ruby.exe) yourself.'
	}
	try {
		$p.WaitForExit()
	} finally {
		if ($job -ne [IntPtr]::Zero) { [void][Px4Windows.KillOnCloseJob]::CloseHandle($job) }
	}
	if ($p.ExitCode -ne 0) { throw "Run of '$RunTarget' failed (exit code $($p.ExitCode))" }
}

switch ($Command) {
	'install' { Invoke-Pixi @('install', '--manifest-path', $Manifest) }
	'env' {
		Import-BuildEnvironment
		Write-Host "PX4 Windows build environment loaded (PX4_SH=$env:PX4_SH)"
		$ErrorActionPreference = $CallerErrorActionPreference # this case is meant to be dot-sourced
	}
	'configure' { Import-BuildEnvironment; Invoke-Configure }
	'build' { Import-BuildEnvironment; Invoke-Build $Target }
	'run' {
		if (-not $Target) { $Target = 'gz_x500' }
		Import-BuildEnvironment
		Invoke-Run $Target # the gz_* targets build px4 and the plugins, then start the simulation
	}
}
