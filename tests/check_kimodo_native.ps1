param(
    [string]$Exe = 'build/km-engine/Release/avatelier_kimodo.exe',
    [string]$Model = 'data/kimodo',
    [int]$Frames = 90,
    [int]$Steps = 20,
    [string]$Device = 'R9700',
    [string]$Reference,
    [switch]$MixedLengths,
    [switch]$Continuous,
    [switch]$GateBenchmark
)
$ErrorActionPreference = 'Stop'
$folder = Join-Path 'build' ('kimodo-check-' + [guid]::NewGuid().ToString('N'))
$settings = [System.Diagnostics.ProcessStartInfo]::new()
$settings.FileName = (Resolve-Path $Exe).Path
$settings.UseShellExecute = $false
$settings.CreateNoWindow = $true
$settings.RedirectStandardInput = $true
$settings.RedirectStandardOutput = $true
$settings.StandardInputEncoding = [System.Text.UTF8Encoding]::new($false)
$settings.Environment.Remove('PYTHONPATH') | Out-Null
$settings.Environment.Remove('PYTHONHOME') | Out-Null
foreach ($value in @('--eve',$Model,'--out',$folder,'--device',$Device,'--duration',($Frames/30).ToString([cultureinfo]::InvariantCulture),'--steps',$Steps)) {
    $settings.ArgumentList.Add([string]$value)
}
$walk = 'A person walks forward.'
$changes = @('A person jumps up.','A person runs forward.','A person turns left.','A person steps back.','A person crouches down.')
if ($MixedLengths) {
    $changes = @(
        "A person walks across the floor, then turns around slowly and waves with their left hand.",
        "A person runs.",
        "A person bends the knees slightly and reaches carefully for a small box on the ground.",
        "A person takes a few steps to the left, pauses for a moment, and then sits down on the floor.",
        "A person jumps."
    )
}
$prompts = @($walk)*5 + $changes + @($walk) + $changes[0..3]
if ($Continuous) {
    if ($MixedLengths) { throw "Choose one workload" }
    $prompts = @($walk) + @(1..40 | ForEach-Object { "A person takes $_ steps." }) +
        @("A person takes 1 steps.", "A person takes 40 steps.")
}
if ($GateBenchmark) {
    if ($Continuous -or $MixedLengths) { throw "Choose one workload" }
    $prompts = @(0..40 | ForEach-Object { "A person takes $_ steps." }) +
        @(0..40 | ForEach-Object { "A person takes $_ steps, turns around slowly, and waves both arms above their head." })
}
$process = [System.Diagnostics.Process]::Start($settings)
$times = @()
try {
    $sent = $false
    while ($null -ne ($line = $process.StandardOutput.ReadLine())) {
        Write-Host $line
        if (!$sent -and $line.Contains('resident GiB=')) {
            $process.Refresh()
            $loaded = $process.Modules | Where-Object { $_.ModuleName -match '^python.*\.dll$' }
            if ($loaded) { throw 'Python runtime detected' }
            foreach ($prompt in $prompts) { $process.StandardInput.WriteLine($prompt) }
            $process.StandardInput.WriteLine('/quit')
            $process.StandardInput.Close()
            $sent = $true
        }
        if ($line -match ' total=([0-9.]+) speed=') {
            $times += [double]::Parse($Matches[1],[cultureinfo]::InvariantCulture)
        }
    }
    $process.WaitForExit()
    if ($process.ExitCode -ne 0 -or $times.Count -ne $prompts.Count) { throw 'Incomplete native inference run' }
} finally {
    if (!$process.HasExited) { $process.StandardInput.Close() }
    $process.Dispose()
}
foreach ($i in 0..($prompts.Count-1)) {
    $stem = Join-Path $folder ('motion-{0:D4}' -f $i)
    $rows = Import-Csv "$stem.csv"
    if ($rows.Count -ne $Frames -or $rows[0].PSObject.Properties.Name.Count -ne 26) { throw "Invalid CSV $stem" }
    $zip = [System.IO.Compression.ZipFile]::OpenRead("$stem.npz")
    try {
        foreach ($array in @('posed_joints.npy','global_rot_mats.npy')) {
            $entry = $zip.GetEntry($array)
            if (!$entry) { throw "Missing $array" }
            $reader = [System.IO.BinaryReader]::new($entry.Open())
            try {
                if ($reader.ReadByte() -ne 147 -or [Text.Encoding]::ASCII.GetString($reader.ReadBytes(5)) -ne 'NUMPY') { throw "Invalid $array" }
                $null = $reader.ReadUInt16()
                $header = [Text.Encoding]::ASCII.GetString($reader.ReadBytes($reader.ReadUInt16()))
                $width = if ($array -eq 'posed_joints.npy') { 3 } else { 9 }
                if ($entry.Length -ne (10+$header.Length+$Frames*30*$width*4)) { throw "Invalid array size $stem" }
                for ($j=0; $j -lt $Frames*30*$width; $j++) {
                    if (![float]::IsFinite($reader.ReadSingle())) { throw "Nonfinite GPU result $stem" }
                }
            } finally { $reader.Dispose() }
        }
    } finally { $zip.Dispose() }
}
if ($Reference) {
    foreach ($clip in Get-ChildItem $folder -Filter "motion-*.npz") {
        $expected = Join-Path $Reference $clip.Name
        if ((Get-FileHash -LiteralPath $expected).Hash -ne (Get-FileHash -LiteralPath $clip.FullName).Hash) {
            throw "NPZ differs from reference: $($clip.Name)"
        }
    }
    Write-Host "All NPZ files match $Reference byte for byte"
}
$groups = @(@(1,4,'repeat'),@(5,9,'new'),@(10,14,'cached'))
if ($Continuous) { $groups = ,@(1,40,'continuous') }
if ($GateBenchmark) { $groups = @(@(1,40,'short'),@(42,81,'long')) }
foreach ($group in $groups) {
    $samples = @($times[$group[0]..$group[1]] | Sort-Object)
    $mid = [int][Math]::Floor($samples.Count/2)
    $median = ($samples[$mid] + $samples[$samples.Count-1-$mid])/2
    if ($Continuous -or $GateBenchmark) {
        $p95 = $samples[[int][Math]::Ceiling(0.95*$samples.Count)-1]
        Write-Host ('{0} n={1} p95={2:F4}s' -f $group[2],$samples.Count,$p95)
    }
    Write-Host ('{0} median={1:F4}s range={2:F4}..{3:F4}s' -f $group[2],$median,$samples[0],$samples[-1])
}
Write-Host "Validated $($times.Count) clips in $folder"
