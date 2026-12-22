import QtQuick 2.12
import QtQuick.Layouts 1.12

Rectangle {
    id: panel
    width: 410
    height: 750
    Layout.minimumWidth: 410
    Layout.preferredWidth: 410
    Layout.minimumHeight: 500
    color: "#142233"
    property var sample: JSON.parse(DrivePanel.telemetry)
    property bool paused: DrivePanel.paused
    property bool fresh: !paused && freshness.running && !!sample.state
    property color ink: "#f2f6fb"
    property color muted: "#a7b9ce"
    property color amber: "#ffb344"
    property color cyan: "#45ddec"
    property int held: DrivePanel.direction
    Timer { id: freshness; interval: 900 }
    property var scenes: ["demo","empty","single","multiple","narrow","moving","occlusion"]
    property var titles: ["Mixed","Empty","Single","Multiple","Narrow","Moving","Occlusion"]
    property int zoom: -1
    property int ticks: 0
    property int visibleTicks: 0
    property int good: 0
    property real errorSum: 0
    property int interventions: 0
    property int recovery: 0
    property int contacts: 0
    property real seconds: 0
    property real speed: 0
    property int front: 0
    property int rear: 0
    property var last: ({})
    Connections {
        target: DrivePanel
        function onTiming(t,r) { panel.seconds=t; panel.speed=r }
        function onPhoto(camera) { if (camera===0) panel.front++; else panel.rear++ }
        function onTouch() { panel.contacts++ }
        function onCleared() {
            ticks=0; visibleTicks=0; good=0; errorSum=0; last={}
            interventions=0; recovery=0; contacts=0; front=0; rear=0
        }
    }
    onSampleChanged: {
        if (sample.state && !DrivePanel.loading) {
            freshness.restart()
            last=sample
            ticks++
            if (sample.intervention) interventions++
            if (sample.recovery) recovery++
            if (sample.distance_m != null) {
                visibleTicks++
                var error=Math.abs(sample.distance_m-1)
                errorSum+=error
                if (error<=0.2) good++
            }
        }
    }

    Flickable {
        anchors.fill: parent; clip: true
        contentHeight: body.height+30
        boundsBehavior: Flickable.StopAtBounds
        Column {
        id: body; x: 15; y: 15; width: 380
        spacing: 9
        Row {
            spacing: 10
            Text { text: "Arena"; font.pixelSize: 20; font.bold: true; color: panel.ink }
            Text { text: DrivePanel.loading ? "Loading…" : DrivePanel.scene==="error" ? "Switch failed" :
                    panel.seconds.toFixed(1)+" s   /   "+panel.speed.toFixed(2)+"×"
                font.pixelSize: 14; color: panel.muted; topPadding: 5 }
        }
        Grid {
            columns: 4; spacing: 5; enabled: !DrivePanel.loading
            Repeater {
                model: panel.titles
                Rectangle {
                    width: 91; height: 30; radius: 5
                    property bool chosen: panel.scenes[index]===DrivePanel.scene
                    color: chosen ? panel.cyan : "#293f57"
                    Text { anchors.centerIn: parent; text: modelData; font.pixelSize: 13
                           color: chosen ? panel.color : panel.ink; font.bold: chosen }
                    MouseArea { anchors.fill: parent; cursorShape: Qt.PointingHandCursor
                        onClicked: DrivePanel.choose(panel.scenes[index]) }
                }
            }
        }
        Row {
            width: parent.width
            enabled: !DrivePanel.loading; spacing: 8
            Repeater {
                model: [panel.paused ? "▶   Play" : "Ⅱ   Pause", "Reset"]
                Rectangle {
                    width: (parent.width-8)/2; height: 36; radius: 7
                    color: action.pressed ? "#78b9a5" : index === 0 ? "#81e2c4" : "#30465e"
                    Text {
                        anchors.centerIn: parent; text: modelData; font.pixelSize: 15; font.bold: true
                        color: index === 0 ? "#112230" : panel.ink
                    }
                    MouseArea {
                        id: action; anchors.fill: parent; cursorShape: Qt.PointingHandCursor
                        onClicked: DrivePanel.control(index === 1)
                    }
                }
            }
        }
        Text { text: panel.zoom<0 ? "TARGET   /   Click a camera to expand" : "TARGET   /   Click to return to both views"; font.pixelSize: 13; color: panel.amber; font.bold: true }
        Row {
            spacing: 6
            Repeater {
                model: ["FRONT","REAR"]
                Rectangle {
                    visible: panel.zoom<0 || panel.zoom===index
                    width: panel.zoom<0 ? 187 : 380
                    height: width*9/16
                    radius: 4; color: "#091524"
                    property int frame: index===0 ? panel.front : panel.rear
                    Text { anchors.centerIn: parent; text: "Waiting for video"; color: panel.muted }
                    Image { anchors.fill: parent; cache: false
                        source: parent.frame ? "image://target/"+modelData.toLowerCase()+"/"+parent.frame : "" }
                    Rectangle { width: 58; height: 20; color: "#bf101b29"
                        Text { anchors.centerIn: parent; color: panel.ink; font.pixelSize: 11; text: modelData } }
                    MouseArea { anchors.fill: parent; cursorShape: Qt.PointingHandCursor
                        onClicked: panel.zoom=panel.zoom<0 ? index : -1 }
                }
            }
        }
        Text { text: panel.paused ? "Press Play to start" : "Hold to drive   ·   Release to stop   ·   W / A / D / S"
               color: panel.muted; font.pixelSize: 12 }
        Grid {
            columns: 3; spacing: 6; width: parent.width
            enabled: !panel.paused && !DrivePanel.loading
            opacity: enabled ? 1 : 0.55
            Repeater {
                model: [
                    {symbol:"↖", label:"Arc left", code:49},
                    {symbol:"↑", label:"Forward", code:87},
                    {symbol:"↗", label:"Arc right", code:50},
                    {symbol:"↶", label:"Left", code:65},
                    {symbol:"■", label:"Stop", code:83},
                    {symbol:"↷", label:"Right", code:68}
                ]
                Rectangle {
                    width: (parent.width-12)/3; height: 54; radius: 8
                    property bool active: panel.held === modelData.code && modelData.code !== 83
                    color: active ? panel.amber : modelData.code === 83 ? "#853b42" :
                           drive.containsMouse ? "#445c75" : "#293f57"
                    Column {
                        anchors.centerIn: parent
                        Text {
                            anchors.horizontalCenter: parent.horizontalCenter
                            text: modelData.symbol; color: active ? panel.color : panel.ink
                            font.pixelSize: 20
                        }
                        Text {
                            anchors.horizontalCenter: parent.horizontalCenter
                            text: modelData.label; color: active ? panel.color : panel.ink
                            font.pixelSize: 12; font.bold: true
                        }
                    }
                    MouseArea {
                        id: drive; anchors.fill: parent; cursorShape: Qt.PointingHandCursor
                        hoverEnabled: true; preventStealing: true
                        onPressed: DrivePanel.drive(modelData.code)
                        onReleased: DrivePanel.halt()
                        onCanceled: DrivePanel.halt()
                        onExited: if (pressed) DrivePanel.halt()
                    }
                }
            }
        }
        Rectangle { width: parent.width; height: 1; color: "#35495c" }
        Text {
            text: "FOLLOWER   /   " + (panel.paused ? "Paused" : !panel.fresh ? "Waiting for data" :
                panel.sample.state.replace(/_/g," ") + (panel.sample.intervention ? "  ·  FILTER" : ""))
            font.pixelSize: 14; font.bold: true; color: panel.cyan
        }
        Grid {
            columns: 3; spacing: 5
            Repeater {
                model: [
                    ["Gap · goal 1 m", last.distance_m!=null ? last.distance_m.toFixed(2)+" m" : "—"],
                    ["In band · visible", visibleTicks ? (100*good/visibleTicks).toFixed(0)+"%" : "—"],
                    ["Mean abs. error", visibleTicks ? (errorSum/visibleTicks).toFixed(2)+" m" : "—"],
                    ["Filter ticks", interventions],["Recovery ticks", recovery],["Contact reports", contacts],
                    ["Control time", last.control_us!=null ? (last.control_us/1000).toFixed(1)+" ms" : "—"],
                    ["SAC inference",last.inference_ms!=null ? last.inference_ms.toFixed(1)+" ms" : "—"],
                    ["Command",last.v!=null ? last.v.toFixed(2)+" m/s" : "—"]]
                Rectangle {
                    width: 123; height: 46; radius: 5; color:"#203448"
                    Column {
                        x:9; y:4
                        Text { text:modelData[0]; color:panel.muted; font.pixelSize:11 }
                        Text { text:modelData[1]; color:panel.ink; font.pixelSize:16; font.bold:true }
                    }
                }
            }
        }
        Text {
            text: (last.controller ? last.controller.replace("_"," ").toUpperCase() + (last.seed ? "  /  "+last.seed : "") : "—")
                  + "   ·   " + visibleTicks + " / " + ticks + " visible ticks"
            color: panel.muted; font.pixelSize: 12
        }
    }
}
}
