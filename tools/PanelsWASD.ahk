#Requires AutoHotkey v2.0
#SingleInstance Force
CoordMode "Mouse", "Screen"
SetDefaultMouseSpeed 0
SendMode "Event"

global iniFile := A_ScriptDir "\PanelsWASD.ini"
global leftX := Integer(IniRead(iniFile, "left", "x", 0))
global leftY := Integer(IniRead(iniFile, "left", "y", 0))
global rightX := Integer(IniRead(iniFile, "right", "x", 0))
global rightY := Integer(IniRead(iniFile, "right", "y", 0))
global radius := Integer(IniRead(iniFile, "stick", "radius", 60))
global enabled := false
global holding := ""

ShowStatus("F6 = save LEFT stick center · F7 = save RIGHT stick center")

F6:: {
    global leftX, leftY
    MouseGetPos &leftX, &leftY
    IniWrite leftX, iniFile, "left", "x"
    IniWrite leftY, iniFile, "left", "y"
    ShowStatus("Left stick saved at " leftX ", " leftY)
}

F7:: {
    global rightX, rightY
    MouseGetPos &rightX, &rightY
    IniWrite rightX, iniFile, "right", "x"
    IniWrite rightY, iniFile, "right", "y"
    ShowStatus("Right stick saved at " rightX ", " rightY)
}

F8:: {
    global enabled
    enabled := !enabled
    if (enabled) {
        SetTimer Tick, 16
    } else {
        SetTimer Tick, 0
        Release()
    }
    ShowStatus()
}

F9:: {
    Release()
    ExitApp
}

PgUp:: {
    global radius
    radius += 10
    IniWrite radius, iniFile, "stick", "radius"
    ShowStatus("Stick throw " radius " px")
}

PgDn:: {
    global radius
    radius := Max(10, radius - 10)
    IniWrite radius, iniFile, "stick", "radius"
    ShowStatus("Stick throw " radius " px")
}

#HotIf enabled
*w::return
*a::return
*s::return
*d::return
*Up::return
*Down::return
*Left::return
*Right::return
#HotIf

Axis(negativeKey, positiveKey) {
    return (GetKeyState(positiveKey, "P") ? 1 : 0) - (GetKeyState(negativeKey, "P") ? 1 : 0)
}

Tick() {
    lx := Axis("a", "d")
    ly := Axis("w", "s")
    rx := Axis("Left", "Right")
    ry := Axis("Up", "Down")
    scale := GetKeyState("Shift", "P") ? 0.5 : 1.0

    if (lx != 0 || ly != 0) {
        Hold("left", leftX, leftY, lx, ly, scale)
    } else if (rx != 0 || ry != 0) {
        Hold("right", rightX, rightY, rx, ry, scale)
    } else {
        Release()
    }
}

Hold(name, cx, cy, vx, vy, scale) {
    global holding
    if (holding != name) {
        Release()
        MouseMove cx, cy
        Click "Down"
        holding := name
    }
    len := Sqrt(vx * vx + vy * vy)
    MouseMove Round(cx + vx / len * radius * scale), Round(cy + vy / len * radius * scale)
}

Release() {
    global holding
    if (holding = "")
        return
    if (holding = "left")
        MouseMove leftX, leftY
    else
        MouseMove rightX, rightY
    Click "Up"
    holding := ""
}

ShowStatus(extra := "") {
    text := "Panels WASD: " (enabled ? "ON" : "OFF")
    if (extra != "")
        text .= "`n" extra
    text .= "`nF6 left stick · F7 right stick · F8 on/off · PgUp/PgDn throw · F9 quit"
    ToolTip text
    SetTimer () => ToolTip(), -4000
}
