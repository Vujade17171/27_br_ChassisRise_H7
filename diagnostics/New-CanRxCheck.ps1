# Generate a separate Keil project using the same STM32 startup, HAL and BSP.
# This does not change the normal target, start the debugger or flash the board.
$ErrorActionPreference = 'Stop'
$mdk = Join-Path (Split-Path -Parent $PSScriptRoot) 'MDK-ARM'
$source = '27_br_ChassisRise_H7'
$target = 'CAN_RX_Check'
$outDir = Join-Path $mdk "_build\$target"
New-Item -ItemType Directory -Path $outDir -Force | Out-Null

foreach ($ext in 'uvprojx','uvoptx') {
    $original = Join-Path $mdk "$source.$ext"
    if ($ext -eq 'uvoptx' -and !(Test-Path -LiteralPath $original)) { continue }
    $content = [IO.File]::ReadAllText($original).Replace($source, $target)
    $content = $content.Replace('../','../../../').Replace('..\','..\..\..\')
    $doc = [Xml.XmlDocument]::new()
    $doc.PreserveWhitespace = $true
    $doc.LoadXml($content)
    $groupNumber = 0
    $fileNumber = 0
    foreach ($group in $doc.SelectNodes('//Group')) {
        if ($group.GroupName -in 'ser','osal') {
            [void]$group.ParentNode.RemoveChild($group)
            continue
        }
        $groupNumber++
        foreach ($file in $group.SelectNodes('Files/File|File')) {
            $name = $file.SelectSingleNode('FileName|FilenameWithoutPath')
            $path = $file.SelectSingleNode('FilePath|PathWithFileName')
            if (($group.GroupName -eq 'app' -and $name.InnerText -ne 'chassis_task.c') -or
                ($group.GroupName -eq 'bsp' -and $name.InnerText -notin 'bsp_can.c','bsp_can.h')) {
                [void]$file.ParentNode.RemoveChild($file)
                continue
            }
            if ($name.InnerText -eq 'chassis_task.c') {
                $name.InnerText = 'can_rx_check.c'
                $path.InnerText = '..\..\..\diagnostics\can_rx_check.c'
            } elseif ($name.InnerText -eq 'startup_stm32h723xx.s') {
                $path.InnerText = '..\..\startup_stm32h723xx.s'
            }
            $fileNumber++
            if ($ext -eq 'uvoptx') {
                $file.GroupNumber = [string]$groupNumber
                $file.FileNumber = [string]$fileNumber
            }
        }
    }
    if ($ext -eq 'uvoptx') {
        $doc.SelectSingleNode('//WatchWindow1').InnerXml =
            '<Ww><count>0</count><WinNumber>1</WinNumber><ItemText>can_check,0x0A</ItemText></Ww>'
        $doc.SelectSingleNode('//Breakpoint').RemoveAll()
    } else {
        foreach ($hook in $doc.SelectNodes('//RunUserProg1|//RunUserProg2')) { $hook.InnerText = '0' }
        if ($doc.SelectNodes("//FileName[.='can_rx_check.c']").Count -ne 1 -or
            $doc.SelectNodes("//FileName[.='chassis_task.c']").Count -ne 0) { throw 'Unexpected project layout' }
    }
    [IO.File]::WriteAllText((Join-Path $outDir "$target.$ext"), $doc.OuterXml, [Text.UTF8Encoding]::new($false))
}
Write-Output (Join-Path $outDir "$target.uvprojx")
