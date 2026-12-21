SET PATH=D:\ARM\ARMCC\Bin;C:\Windows\system32;C:\Windows;C:\Windows\System32\Wbem;C:\Windows\System32\WindowsPowerShell\v1.0\;C:\Windows\System32\OpenSSH\;C:\Program Files\Git\cmd;C:\Users\Â¦Ó±\AppData\Local\Microsoft\WindowsApps;D:\Microsoft VS Code\bin;D:\Microsoft VS Code\bin\copilot-shim
SET CPU_TYPE=STM32F103ZE
SET CPU_VENDOR=STMicroelectronics
SET UV2_TARGET=´úÂëÄ£°å
SET CPU_CLOCK=0x00B71B00
"D:\ARM\ARMCC\Bin\ArmAsm" --Via "..\..\output\startup_stm32f10x_hd._ia"
"D:\ARM\ARMCC\Bin\ArmCC" --Via "..\..\output\core_cm3.__i"
"D:\ARM\ARMCC\Bin\ArmCC" --Via "..\..\output\system_stm32f10x.__i"
"D:\ARM\ARMCC\Bin\ArmCC" --Via "..\..\output\misc.__i"
"D:\ARM\ARMCC\Bin\ArmCC" --Via "..\..\output\stm32f10x_gpio.__i"
"D:\ARM\ARMCC\Bin\ArmCC" --Via "..\..\output\stm32f10x_rcc.__i"
"D:\ARM\ARMCC\Bin\ArmCC" --Via "..\..\output\main.__i"
"D:\ARM\ARMCC\Bin\ArmCC" --Via "..\..\output\tasks.__i"
"D:\ARM\ARMCC\Bin\ArmCC" --Via "..\..\output\queue.__i"
"D:\ARM\ARMCC\Bin\ArmCC" --Via "..\..\output\list.__i"
"D:\ARM\ARMCC\Bin\ArmCC" --Via "..\..\output\timers.__i"
"D:\ARM\ARMCC\Bin\ArmCC" --Via "..\..\output\myport.__i"
"D:\ARM\ARMCC\Bin\ArmAsm" --Via "..\..\output\portasm._ia"
"D:\ARM\ARMCC\Bin\ArmCC" --Via "..\..\output\heap_4.__i"
"D:\ARM\ARMCC\Bin\ArmLink" --Via "..\..\Output\YING33333338.lnp"
"D:\ARM\ARMCC\Bin\fromelf.exe" "..\..\Output\YING33333338.axf" --i32combined --output "..\..\Output\YING33333338.hex"
