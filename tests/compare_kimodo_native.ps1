param(
    [Parameter(Mandatory)][string]$Reference,
    [Parameter(Mandatory)][string]$Candidate
)
$ErrorActionPreference = 'Stop'
function Read-JointPositions($path) {
    $zip = [IO.Compression.ZipFile]::OpenRead($path)
    try {
        $reader = [IO.BinaryReader]::new($zip.GetEntry('posed_joints.npy').Open())
        try {
            $null = $reader.ReadBytes(8)
            $header = [Text.Encoding]::ASCII.GetString($reader.ReadBytes($reader.ReadUInt16()))
            if ($header -notmatch '<f4') { throw "Expected float32 in $path" }
            $data = $reader.ReadBytes([int]$zip.GetEntry('posed_joints.npy').Length)
            return ,$data
        } finally { $reader.Dispose() }
    } finally { $zip.Dispose() }
}
$files = @(Get-ChildItem $Reference -Filter 'motion-*.npz')
if (!$files.Count) { throw 'No reference clips' }
$total = 0.0
$count = 0
$maximum = 0.0
foreach ($file in $files) {
    $a = Read-JointPositions $file.FullName
    $b = Read-JointPositions (Resolve-Path (Join-Path $Candidate $file.Name)).Path
    if (!$a.Length -or $a.Length % 360 -or $a.Length -ne $b.Length) { throw "Size mismatch $file" }
    for ($i=0; $i -lt $a.Length; $i+=12) {
        $square = 0.0
        for ($j=$i; $j -lt $i+12; $j+=4) {
            $delta = [BitConverter]::ToSingle($a,$j) - [BitConverter]::ToSingle($b,$j)
            $square += $delta*$delta
        }
        $distance = 1000 * [Math]::Sqrt($square)
        if (![double]::IsFinite($distance)) { throw "Invalid position $file" }
        if ($distance -gt $maximum) { $maximum = $distance; $worst = $file.Name }
        $total += $distance
        $count++
    }
}
'{0} clips, {1} joint samples, mean={2:F3} mm max={3:F3} mm {4}' -f $files.Count,$count,($total/$count),$maximum,$worst
