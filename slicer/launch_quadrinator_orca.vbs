' Silent Windows launcher for Quadrinator-Orca Desktop GUI (zero console window)
Set shell = CreateObject("WScript.Shell")
Dim cmd, i, arg
cmd = "wsl.exe -d Ubuntu-24.04 -e /usr/local/bin/quadrinator-orca"
For i = 0 To WScript.Arguments.Count - 1
    arg = Replace(WScript.Arguments(i), """", "\""")
    cmd = cmd & " """ & arg & """"
Next
shell.Run cmd, 0, False
