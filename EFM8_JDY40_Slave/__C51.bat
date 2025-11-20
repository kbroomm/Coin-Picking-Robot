@echo off
::This file was created automatically by CrossIDE to compile with C51.
C:
cd "\Users\kikin\OneDrive\Desktop\Project 2 - 291\EFM8_JDY40_test_Slave\"
"C:\Users\kikin\OneDrive\Documents\c51\call51\Bin\c51.exe" --use-stdout  "C:\Users\kikin\OneDrive\Desktop\Project 2 - 291\EFM8_JDY40_test_Slave\Robot_Base - Copy.c"
if not exist hex2mif.exe goto done
if exist Robot_Base - Copy.ihx hex2mif Robot_Base - Copy.ihx
if exist Robot_Base - Copy.hex hex2mif Robot_Base - Copy.hex
:done
echo done
echo Crosside_Action Set_Hex_File C:\Users\kikin\OneDrive\Desktop\Project 2 - 291\EFM8_JDY40_test_Slave\Robot_Base - Copy.hex
