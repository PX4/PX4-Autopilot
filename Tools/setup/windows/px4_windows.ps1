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
PS> Tools\setup\windows\px4_windows.ps1 test
Builds, then checks that SITL works: starts gz_x500 with Gazebo headless,
checks the simulated sensors and clock, starts a stand-in ground station on
UDP 14550 (px4_windows_gcs.py), takes off, lands, shuts PX4 down and checks
that Gazebo stopped too. Prints PASS or FAIL per check, exits with 1 if any
failed and keeps the logs in build\px4_sitl_windows\test. `test sihsim_quadx`
does the same with SIH instead of Gazebo; -Gui shows the Gazebo GUI.

.EXAMPLE
PS> Tools\setup\windows\px4_windows.ps1 test sihsim_quadx -SpeedFactor 10
The same test with the simulation running ten times as fast as real time
(PX4_SIM_SPEED_FACTOR); the clock check then compares with that speed.
-SpeedFactor works with run too.

.EXAMPLE
PS> . Tools\setup\windows\px4_windows.ps1 env
Dot-sourced: loads the build environment into the current PowerShell session.
#>
[CmdletBinding()]
param(
	[Parameter(Position = 0)]
	[ValidateSet('install', 'configure', 'build', 'run', 'test', 'env')]
	[string]$Command = 'build',

	# CMake target: what to build (build), the simulation target to run (run),
	# e.g. px4, gz_x500, gz_x500_baylands, or to test (test: gz_x500 or sihsim_quadx).
	[Parameter(Position = 1)]
	[string]$Target,

	# test: show the Gazebo GUI (by default the test runs Gazebo headless).
	[switch]$Gui,

	# run and test: how fast the simulation runs compared with real time
	# (PX4_SIM_SPEED_FACTOR), e.g. 5 for five times as fast. 0: real time, or the
	# PX4_SIM_SPEED_FACTOR already set.
	[double]$SpeedFactor = 0,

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
	foreach ($name in 'SSL_CERT_DIR', 'SSL_CERT_FILE') {
		# Set for the environment's programs by an earlier activation in this
		# session; pixi has certificates of its own and warns about these.
		$value = [Environment]::GetEnvironmentVariable($name)
		if ($value -and $value.StartsWith((Join-Path $PSScriptRoot '.pixi'), [StringComparison]::OrdinalIgnoreCase)) {
			$psi.EnvironmentVariables.Remove($name)
		}
	}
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
	if (-not ('Px4Windows.JobObject' -as [type])) {
		Add-Type -TypeDefinition @'
using System;
using System.Runtime.InteropServices;

namespace Px4Windows
{
	public static class JobObject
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

		[StructLayout(LayoutKind.Sequential)]
		struct BasicProcessIdList
		{
			public uint NumberOfAssignedProcesses;
			public uint NumberOfProcessIdsInList;
			[MarshalAs(UnmanagedType.ByValArray, SizeConst = 1024)] public UIntPtr[] ProcessIdList;
		}

		const int JobObjectBasicProcessIdList = 3;
		const int JobObjectExtendedLimitInformation = 9;
		const uint JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE = 0x2000;

		[DllImport("kernel32.dll", SetLastError = true, CharSet = CharSet.Unicode)]
		static extern IntPtr CreateJobObject(IntPtr attributes, string name);

		[DllImport("kernel32.dll", SetLastError = true)]
		static extern bool SetInformationJobObject(IntPtr job, int infoClass, ref ExtendedLimitInformation info, int length);

		[DllImport("kernel32.dll", SetLastError = true)]
		static extern bool QueryInformationJobObject(IntPtr job, int infoClass, ref BasicProcessIdList info, int length, IntPtr returned);

		[DllImport("kernel32.dll", SetLastError = true)]
		public static extern bool AssignProcessToJobObject(IntPtr job, IntPtr process);

		[DllImport("kernel32.dll", SetLastError = true)]
		public static extern bool CloseHandle(IntPtr handle);

		// The IDs of the processes in the job that are still running.
		public static ulong[] ProcessIds(IntPtr job)
		{
			var list = new BasicProcessIdList();
			list.ProcessIdList = new UIntPtr[1024];
			if (!QueryInformationJobObject(job, JobObjectBasicProcessIdList, ref list, Marshal.SizeOf(list), IntPtr.Zero))
			{
				return new ulong[0];
			}
			var ids = new ulong[list.NumberOfProcessIdsInList];
			for (int i = 0; i < ids.Length; i++) { ids[i] = list.ProcessIdList[i].ToUInt64(); }
			return ids;
		}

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
	return [Px4Windows.JobObject]::Create()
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
	if ($SpeedFactor -gt 0) { $psi.EnvironmentVariables['PX4_SIM_SPEED_FACTOR'] = $SpeedFactor.ToString([cultureinfo]::InvariantCulture) }
	$p = [System.Diagnostics.Process]::Start($psi)
	if ($job -eq [IntPtr]::Zero -or -not [Px4Windows.JobObject]::AssignProcessToJobObject($job, $p.Handle)) {
		Write-Warning 'Could not put the run in a job object: if PX4 fails to start, stop the Gazebo processes (ruby.exe) yourself.'
	}
	try {
		$p.WaitForExit()
	} finally {
		if ($job -ne [IntPtr]::Zero) { [void][Px4Windows.JobObject]::CloseHandle($job) }
	}
	if ($p.ExitCode -ne 0) { throw "Run of '$RunTarget' failed (exit code $($p.ExitCode))" }
}

function Invoke-Px4Command([string[]]$Arguments, [int]$TimeoutSeconds = 20) {
	# Runs a command in the running PX4 (instance 0) the way pxh would, through its
	# client px4-<command>.exe, and returns the output lines.
	$psi = New-Object System.Diagnostics.ProcessStartInfo
	$psi.FileName = Join-Path $BuildDir "bin\px4-$($Arguments[0]).exe"
	$psi.Arguments = (@('--instance', '0') + @($Arguments | Select-Object -Skip 1)) -join ' '
	$psi.UseShellExecute = $false
	$psi.RedirectStandardOutput = $true
	$psi.RedirectStandardError = $true
	$p = [System.Diagnostics.Process]::Start($psi)
	$stdout = $p.StandardOutput.ReadToEndAsync()
	$stderr = $p.StandardError.ReadToEndAsync()
	if (-not $p.WaitForExit($TimeoutSeconds * 1000)) {
		$p.Kill()
		return @("px4-$($Arguments[0]) did not return within $TimeoutSeconds s")
	}
	return @(($stdout.Result + $stderr.Result) -split "`r?`n" | Where-Object { $_ })
}

function Get-Px4TopicField([string]$Topic, [string]$Field) {
	# One field of the latest message of a uORB topic (px4-listener), or $null.
	foreach ($line in (Invoke-Px4Command @('listener', $Topic, '-n', '1'))) {
		if ($line -match "^\s+${Field}:\s+(\S+)") { return $Matches[1] }
	}
	return $null
}

function Add-TestResult([string]$Check, [string]$Result, [string]$Detail) {
	$script:TestResults += [pscustomobject]@{ Check = $Check; Result = $Result; Detail = $Detail }
	$color = @{ PASS = 'Green'; FAIL = 'Red'; WARN = 'Yellow'; SKIP = 'DarkGray' }[$Result]
	Write-Host ('{0,-5}' -f $Result) -ForegroundColor $color -NoNewline
	Write-Host (' {0}: {1}' -f $Check, $Detail)
}

function Wait-Until([int]$Seconds, [scriptblock]$Condition) {
	# Evaluates $Condition once a second until it returns $true or $Seconds pass.
	$deadline = (Get-Date).AddSeconds($Seconds)
	while ($true) {
		if (& $Condition) { return $true }
		if ((Get-Date) -ge $deadline) { return $false }
		Start-Sleep -Seconds 1
	}
}

function Invoke-Test([string]$TestTarget) {
	# Starts PX4 with a simulator like `run` does, but in the background (px4 -d,
	# no pxh shell) and with Gazebo headless unless -Gui is given, then checks
	# that it works: PX4 starts, the simulated sensors and lockstep run, a ground
	# station sees PX4 over MAVLink, the vehicle takes off and lands, and px4 and
	# everything it started exit. Sets $script:TestResults.
	$ErrorActionPreference = 'Continue'
	$script:TestResults = @()
	$simEnv = switch ($TestTarget) {
		'gz_x500' { @{ PX4_SIM_MODEL = 'gz_x500'; GZ_IP = '127.0.0.1' } }
		'sihsim_quadx' { @{ PX4_SIM_MODEL = 'sihsim_quadx'; PX4_SIMULATOR = 'sihsim' } }
		default { throw "test runs gz_x500 or sihsim_quadx, not '$TestTarget'" }
	}
	Invoke-Build 'px4' | Out-Host
	if ($TestTarget -like 'gz_*') { Invoke-Build 'px4_gz_plugins' | Out-Host }

	$logDir = Join-Path $BuildDir ('test\{0:yyyyMMdd-HHmmss}-{1}' -f (Get-Date), $TestTarget)
	New-Item -ItemType Directory -Force -Path $logDir | Out-Null
	$px4Log = Join-Path $logDir 'px4.log'
	$gcsSummary = Join-Path $logDir 'gcs.json'
	$rootfs = Join-Path $BuildDir 'rootfs'
	New-Item -ItemType Directory -Force -Path $rootfs | Out-Null
	$readLog = { Get-Content -Raw -ErrorAction SilentlyContinue $px4Log }

	$psi = New-Object System.Diagnostics.ProcessStartInfo
	$psi.FileName = Join-Path $env:SystemRoot 'System32\cmd.exe'
	$psi.Arguments = '/d /s /c ""{0}" -d > "{1}" 2>&1"' -f (Join-Path $BuildDir 'bin\px4.exe'), $px4Log
	$psi.WorkingDirectory = $rootfs
	$psi.UseShellExecute = $false
	foreach ($name in $simEnv.Keys) { $psi.EnvironmentVariables[$name] = $simEnv[$name] }
	if ($Gui) { $psi.EnvironmentVariables.Remove('HEADLESS') } else { $psi.EnvironmentVariables['HEADLESS'] = '1' }
	if (-not $psi.EnvironmentVariables.ContainsKey('GZ_PARTITION')) {
		# Gazebo transport only talks within a partition: this keeps the test's
		# Gazebo apart from any other Gazebo running on this computer.
		$psi.EnvironmentVariables['GZ_PARTITION'] = 'px4_windows_test'
	}
	if ($SpeedFactor -gt 0) { $psi.EnvironmentVariables['PX4_SIM_SPEED_FACTOR'] = $SpeedFactor.ToString([cultureinfo]::InvariantCulture) }
	$speed = 1.0
	if ($psi.EnvironmentVariables.ContainsKey('PX4_SIM_SPEED_FACTOR') -and
		-not [double]::TryParse($psi.EnvironmentVariables['PX4_SIM_SPEED_FACTOR'], [Globalization.NumberStyles]::Float,
			[cultureinfo]::InvariantCulture, [ref]$speed) -or $speed -le 0) { $speed = 1.0 }
	# Waits are in wall-clock time: a simulation slower than real time needs longer.
	$stretch = [math]::Max(1.0, 1.0 / $speed)

	$notes = @()
	if (-not $Gui) { $notes += 'no GUI' }
	if ($speed -ne 1.0) { $notes += '{0}x real time' -f $speed }
	Write-Host "Starting PX4 with $TestTarget$(if ($notes) { ' (' + ($notes -join ', ') + ')' }), logs in $logDir"
	$job = New-KillOnCloseJob
	$gcs = $null
	$t0 = Get-Date
	$px4 = [System.Diagnostics.Process]::Start($psi)
	$inJob = $job -ne [IntPtr]::Zero -and [Px4Windows.JobObject]::AssignProcessToJobObject($job, $px4.Handle)
	try {
		$started = Wait-Until 240 {
			$log = & $readLog
			$px4.HasExited -or $log -match 'Startup script returned'
		}
		$started = $started -and ((& $readLog) -match 'Startup script returned successfully')
		if (-not $started) {
			$detail = 'see the last lines of px4.log below'
			if ($job -ne [IntPtr]::Zero) {
				# What px4 started and is still running shows where the startup stopped.
				$processes = @(foreach ($id in [Px4Windows.JobObject]::ProcessIds($job)) {
						$p = Get-CimInstance Win32_Process -Filter "ProcessId=$id" -ErrorAction SilentlyContinue
						if ($p) { '{0} (parent {1}) {2}: {3}' -f $p.ProcessId, $p.ParentProcessId, $p.Name, $p.CommandLine }
					})
				if ($processes.Count -gt 0) {
					$processes | Set-Content -Encoding utf8 (Join-Path $logDir 'processes.txt')
					$detail += ', and processes.txt for what was still running'
				}
			}
			Add-TestResult 'PX4 starts' FAIL $detail
			return
		}
		Add-TestResult 'PX4 starts' PASS ('{0:N0} s' -f ((Get-Date) - $t0).TotalSeconds)
		if ($inJob -and @([Px4Windows.JobObject]::ProcessIds($job)).Count -lt 2) { $inJob = $false } # px4.exe started before cmd.exe joined the job

		# A ground station on UDP 14550: PX4 does not arm without one.
		$gcsScript = Join-Path $PSScriptRoot 'px4_windows_gcs.py'
		$gcs = Start-Process -FilePath (Join-Path $env:CONDA_PREFIX 'python.exe') -NoNewWindow -PassThru `
			-ArgumentList '-I', "`"$gcsScript`"", '--seconds', '600', '--summary-file', "`"$gcsSummary`"" `
			-RedirectStandardOutput (Join-Path $logDir 'gcs.log') -RedirectStandardError (Join-Path $logDir 'gcs_err.log')
		if ($job -ne [IntPtr]::Zero) { [void][Px4Windows.JobObject]::AssignProcessToJobObject($job, $gcs.Handle) }

		$accelZ = Get-Px4TopicField 'sensor_accel' 'z'
		if ($accelZ -and [double]$accelZ -lt -9.0 -and [double]$accelZ -gt -10.6) {
			Add-TestResult 'Simulated sensors' PASS "accelerometer z = $accelZ m/s^2 (gravity)"
		} else {
			Add-TestResult 'Simulated sensors' FAIL "accelerometer z = $(if ($accelZ) { $accelZ } else { 'no sensor_accel data' })"
		}

		# Lockstep: how far simulation time (PX4's clock) moves per second of wall-clock time.
		$w1 = Get-Date; $s1 = Get-Px4TopicField 'sensor_accel' 'timestamp'
		Start-Sleep -Seconds 5
		$w2 = Get-Date; $s2 = Get-Px4TopicField 'sensor_accel' 'timestamp'
		if ($s1 -and $s2 -and [double]$s2 -gt [double]$s1) {
			$rtf = (([double]$s2 - [double]$s1) / 1e6) / ($w2 - $w1).TotalSeconds
			$slow = $rtf -lt 0.5 * $speed
			Add-TestResult 'Simulation clock' $(if ($slow) { 'WARN' } else { 'PASS' }) ('real-time factor {0:N2}{1}{2}' -f $rtf,
				$(if ($speed -ne 1.0) { " of $speed requested" }), $(if ($slow) { ' (slow: the computer may be too busy)' }))
		} else {
			Add-TestResult 'Simulation clock' FAIL 'simulation time does not advance'
		}

		$readyWait = [int](90 * $stretch)
		if (-not (Wait-Until $readyWait { (& $readLog) -match 'Ready for takeoff' })) {
			Add-TestResult 'Ready for takeoff' FAIL "PX4 did not report `"Ready for takeoff!`" within $readyWait s (see px4.log)"
		} else {
			Add-TestResult 'Ready for takeoff' PASS 'preflight checks pass'
			$armedAndUp = $false
			foreach ($attempt in 1..3) {
				$reply = Invoke-Px4Command @('commander', 'takeoff')
				$armedAndUp = Wait-Until (20 * $stretch) {
					$z = Get-Px4TopicField 'vehicle_local_position' 'z'
					(Get-Px4TopicField 'vehicle_status' 'arming_state') -eq '2' -and $z -and [double]$z -lt -1.5
				}
				if ($armedAndUp) { break }
			}
			if ($armedAndUp) {
				# Let it finish the climb to the takeoff altitude (MIS_TAKEOFF_ALT, 2.5 m by default).
				[void](Wait-Until (15 * $stretch) { [double](Get-Px4TopicField 'vehicle_local_position' 'z') -lt -2.2 })
			}
			$z = Get-Px4TopicField 'vehicle_local_position' 'z'
			if ($armedAndUp) {
				Add-TestResult 'Takeoff' PASS ('armed, {0:N1} m above the start' -f (-[double]$z))
				[void](Invoke-Px4Command @('commander', 'land'))
				$landWait = [int](60 * $stretch)
				$landed = Wait-Until $landWait {
					(Get-Px4TopicField 'vehicle_land_detected' 'landed') -eq 'True' -and
					(Get-Px4TopicField 'vehicle_status' 'arming_state') -eq '1'
				}
				if ($landed) { Add-TestResult 'Landing' PASS 'landed and disarmed' }
				else { Add-TestResult 'Landing' FAIL "not landed and disarmed $landWait s after `"commander land`"" }
			} else {
				Add-TestResult 'Takeoff' FAIL ("not armed and above 1.5 m after 3 attempts (z = $z): " + ($reply -join ' '))
				Add-TestResult 'Landing' SKIP 'no takeoff'
			}
		}

		if (-not $gcs.HasExited) { $gcs.Kill() } # started above
		[void]$gcs.WaitForExit(5000)
		$summary = $null
		if (Test-Path $gcsSummary) { $summary = Get-Content -Raw $gcsSummary | ConvertFrom-Json }
		if ($summary -and $summary.px4_heartbeat) {
			Add-TestResult 'MAVLink' PASS ("{0} messages ({1} kinds) to the ground station on UDP 14550{2}" -f
				$summary.messages, $summary.message_ids, $(if ($summary.armed_seen) { ', armed state seen' }))
		} elseif ((Get-Content -Raw -ErrorAction SilentlyContinue (Join-Path $logDir 'gcs.log')) -match 'cannot bind') {
			Add-TestResult 'MAVLink' SKIP 'UDP 14550 is in use (QGroundControl?): close it to run this check'
		} else {
			Add-TestResult 'MAVLink' FAIL 'the ground station on UDP 14550 received no PX4 heartbeat'
		}

		[void](Invoke-Px4Command @('shutdown'))
		if ($px4.WaitForExit(30000)) {
			Add-TestResult 'Shutdown' PASS 'px4 exited'
		} else {
			Add-TestResult 'Shutdown' FAIL 'px4 still running 30 s after "shutdown"'
		}
	} finally {
		if ($gcs -and -not $gcs.HasExited) { $gcs.Kill() } # started above
		if ($px4.HasExited -and $inJob) {
			# px4.exe ends what it started (Gazebo) when it exits, so nothing of
			# the run should be left in this script's job.
			$state = @{ Left = @() }
			[void](Wait-Until 10 { $state.Left = @([Px4Windows.JobObject]::ProcessIds($job)); $state.Left.Count -eq 0 })
			if ($state.Left.Count -eq 0) {
				Add-TestResult 'Cleanup' PASS 'nothing px4 started is still running'
			} else {
				$names = $state.Left | ForEach-Object { $pr = Get-Process -Id ([int]$_) -ErrorAction SilentlyContinue; if ($pr) { $pr.ProcessName } }
				Add-TestResult 'Cleanup' FAIL "still running after px4 exited: $($names -join ', ')"
			}
		}
		if ($job -ne [IntPtr]::Zero) { [void][Px4Windows.JobObject]::CloseHandle($job) } # ends whatever is left
		$warnings = @(Select-String -Path $px4Log -Pattern 'DynamicFactory' -ErrorAction SilentlyContinue).Count
		if ($warnings -gt 0) { Add-TestResult 'gz-msgs warnings' WARN "$warnings DynamicFactory lines in px4.log" }
		if (@($script:TestResults | Where-Object Result -EQ 'FAIL').Count -gt 0) {
			Write-Host "`nLast lines of $px4Log`:"
			Get-Content -Tail 25 -ErrorAction SilentlyContinue $px4Log | Out-Host
		}
	}
}

function Write-TestSummary([string]$TestTarget) {
	$failed = @($script:TestResults | Where-Object Result -EQ 'FAIL').Count
	$passed = @($script:TestResults | Where-Object Result -EQ 'PASS').Count
	$color = if ($failed -gt 0) { 'Red' } else { 'Green' }
	Write-Host ("`nTest of {0}: {1}, {2} passed, {3} failed" -f $TestTarget, $(if ($failed -gt 0) { 'FAILED' } else { 'PASSED' }), $passed, $failed) -ForegroundColor $color
	return $failed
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
	'test' {
		if (-not $Target) { $Target = 'gz_x500' }
		Import-BuildEnvironment
		Invoke-Test $Target
		if ((Write-TestSummary $Target) -gt 0) { exit 1 }
	}
}
