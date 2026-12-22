"""Native pygame dashboard. Coordinates are in metres, with +y up."""

from functools import lru_cache
from itertools import groupby
from math import cos, pi, sin, sqrt
from pathlib import Path
import os

import pygame as pg


BACKGROUND = "#0a111c"
PANEL = "#101c2a"
FIELD = "#172638"
HOVER = "#213951"
EDGE = "#2a4056"
WHITE = "#eef5fd"
TEXT = "#bed0df"
MUTED = "#96acc0"
CYAN = "#49dce9"
AMBER = "#ffc369"
GREEN = "#66e4b4"
RED = "#ff8383"
PINK = "#e0abff"
MONO = "Consolas"
UI = "segoeui"
BOLD = "segoeuisemibold"


@lru_cache(maxsize=48)
def _font(face, size):
    if face == UI:
        # SysFont sometimes resolves the light variant, difficult to read at 14 px.
        regular = Path(os.environ.get("WINDIR", "C:/Windows")) / "Fonts/segoeui.ttf"
        if regular.is_file():
            return pg.font.Font(str(regular), size)
    return pg.font.SysFont(face, size)


@lru_cache(maxsize=384)
def _label(text, face, size, color):
    return _font(face, size).render(text, True, color)


def _number(value, units="", precision=2):
    if value is None:
        return "—"
    return f"{value:.{precision}f}{units}"


class Dashboard:
    def __init__(self):
        self.buttons = []
        self.arena = pg.Rect(0, 0, 0, 0)

    def hit(self, pos):
        for rect, action, value in self.buttons:
            if rect.collidepoint(pos):
                return action, value
        return None

    def world(self, pos):
        if self.arena.collidepoint(pos):
            return ((pos[0] - self.arena.left) / self.unit,
                    (self.arena.bottom - pos[1]) / self.unit)
        return None

    def _point(self, xy):
        return (round(self.arena.left + xy[0] * self.unit),
                round(self.arena.bottom - xy[1] * self.unit))

    def _text(self, text, x, y, size=14, color=TEXT, face=UI, align="left", limit=None):
        size = round(size * self.scale)
        text = str(text)
        if limit:
            font = _font(face, size)
            if font.size(text)[0] > limit:
                text = text[:max(1, int(limit / font.size("i")[0]))]
                while text and font.size(text + "…")[0] > limit:
                    text = text[:-1]
                text += "…"
        image = _label(text, face, size, color)
        rect = image.get_rect(centery=round(y))
        setattr(rect, align, round(x))
        self.screen.blit(image, rect)
        return rect

    def _region(self, rect, action, value=None):
        self.buttons.append((rect.copy(), action, value))
        return rect.collidepoint(self.cursor)

    def _button(self, rect, label, action, *, enabled=True, primary=False, active=False):
        focus = enabled and self._region(rect, action)
        background = HOVER if focus else FIELD
        ink = WHITE if enabled else MUTED
        if primary:
            background = "#8eeff2" if focus else CYAN
            ink = BACKGROUND
        if active:
            background, ink = "#492832", RED
        pg.draw.rect(self.screen, background, rect, border_radius=6)
        if not primary:
            pg.draw.rect(self.screen, RED if active else EDGE, rect, 1, border_radius=6)
        self._text(label, *rect.center, 14, ink, BOLD, "centerx", rect.width - 8)

    def _header(self, view):
        s = self.scale
        cy = self.top // 2
        center = (round(32 * s), cy)
        for radius in (7, 14):
            pg.draw.circle(self.screen, CYAN, center, round(radius * s), 2)
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            pg.draw.line(self.screen, CYAN, (center[0] + dx * 11*s, cy + dy * 11*s),
                         (center[0] + dx * 18*s, cy + dy * 18*s), 2)
        self._text("Target following", 62*s, cy, 21, WHITE, BOLD)
        self._text("IR-SIM", 241*s, cy + s, 14, MUTED, MONO)
        status = view["status"]
        tint = {"Running": GREEN, "Paused": AMBER, "Ended": RED}.get(status, CYAN)
        center_x = self.screen.get_width() // 2
        pg.draw.circle(self.screen, tint, (center_x - 90*s, cy), round(4*s))
        self._text(status, center_x - 78*s, cy, 15, tint, BOLD)
        self._text(f'{view["row"]["step"] / 10:.1f} s', center_x + 107*s, cy, 16,
                   WHITE, MONO, "right")
        button = pg.Rect(self.screen.get_width() - 151*s, cy-18*s, 132*s, 36*s)
        label = {"Ended": "Reset", "Paused": "Resume", "Running": "Pause",
                 "Editing": "Finish layout"}.get(status, "Start replay" if view["replay"] else "Start")
        action = {"Ended": "reset", "Editing": "edit"}.get(status, "start")
        self._button(button, label, action, primary=True)
        button.width = round(82*s)
        button.right = self.screen.get_width() - round(161*s)
        if status != "Ended" and status != "Editing":
            self._button(button, "Reset", "reset")
        markers = []
        if view["replay"]:
            markers.append("REPLAY")
        if view["recording"]:
            markers.append("REC")
        self._text("  ".join(markers), button.left - 18*s, cy, 14,
                   RED if view["recording"] else AMBER, MONO, "right")

    def _footer(self, view):
        s = self.scale
        editing = view["status"] == "Editing"
        y = (self.bottom + self.screen.get_height()) // 2
        if editing:
            hints = [("Click", "Add obstacle"), ("Drag", "Move obstacle"),
                     ("Right click", "Remove obstacle"), ("Esc", "Exit")]
        elif view["replay"]:
            hints = [("Replay", "Recorded target commands"), ("P", "Pause / resume"),
                     ("R", "Reset"), ("Esc", "Exit")]
        else:
            hints = [("W / ↑", "Forward"), ("A D / ← →", "Turn"), ("S / ↓ / Space", "Stop"),
                     ("P", "Pause / resume"), ("R", "Reset"), ("Esc", "Exit")]
        x = round(19*s)
        for keys, label in hints:
            key = pg.Rect(x, y - 12*s, _font(BOLD, round(13*s)).size(keys)[0] + 16*s, 24*s)
            pg.draw.rect(self.screen, FIELD, key, border_radius=4)
            pg.draw.rect(self.screen, EDGE, key, 1, border_radius=4)
            self._text(keys, *key.center, 13, WHITE, BOLD, "centerx")
            right = self._text(label, key.right + 7*s, y, 13).right
            x = right + round(24*s)

    def _setup(self, view):
        s = self.scale
        pad = round(18*s)
        width = self.left - pad*2
        self._text("Session setup", pad, self._y(26), 17, WHITE, BOLD)
        for index, (name, label) in enumerate((
            ("scenario", "World"), ("controller", "Controller"), ("seed", "SAC checkpoint")
        )):
            value = view[name]
            if name == "seed" and view["controller"].startswith("Classical"):
                label = "SAC checkpoint (inactive)"
            options = view[name + "s"]
            line = 58 + index*66
            self._text(label, pad, self._y(line), 13, MUTED, BOLD)
            box = pg.Rect(pad, self._y(line + 29) - 18*s, width, 36*s)
            pg.draw.rect(self.screen, FIELD, box, border_radius=5)
            pg.draw.rect(self.screen, EDGE, box, 1, border_radius=5)
            choice = options.index(value)
            for direction in (-1, 1):
                area = box.copy()
                area.width //= 2
                if direction > 0:
                    area.left = box.centerx
                    area.width = box.right - area.left
                hover = self._region(area, name, options[(choice + direction) % len(options)])
                x = box.centerx + direction * (box.width/2 - 15*s)
                y = box.centery
                pg.draw.lines(self.screen, CYAN if hover else MUTED, False,
                              [(x-2*direction*s, y-4*s), (x+2*direction*s, y),
                               (x-2*direction*s, y+4*s)], 2)
            if name == "seed":
                value = "Historical · 42" if value == 42 else f"Seed {value}"
            if value == "Multiple static obstacles":
                value = "Multiple static"
            self._text(value, *box.center, 14, WHITE, BOLD, "centerx", width - 50*s)
        editing = view["status"] == "Editing"
        edit_box = pg.Rect(pad, self._y(248), width, 34*s)
        if editing:
            self._text("Drag to move a disk", *edit_box.center, 14, CYAN, BOLD, "centerx")
        else:
            self._button(edit_box, "Edit layout", "edit")
        pg.draw.line(self.screen, EDGE, (pad, self._y(299)), (self.left-pad, self._y(299)))
        self._text("View layers", pad, self._y(322), 17, WHITE, BOLD)
        for i, (layer, name) in enumerate((
            ("LiDAR", "LiDAR beams"), ("Headings", "Robot headings"),
            ("Band", "Distance band"), ("Trails", "Trajectories"),
            ("Estimate", "Target estimate"), ("Truth", "Hidden target truth")
        )):
            y = self._y(352 + 28*i)
            on = view["layers"][layer]
            hovered = self._region(pg.Rect(pad, y - 13*s, width, 26*s), "layer", layer)
            self._text(name, pad, y, 14, WHITE if hovered else TEXT)
            switch = pg.Rect(self.left-pad-29*s, y - 8*s, 29*s, 16*s)
            pg.draw.rect(self.screen, "#14727f" if on else EDGE, switch, border_radius=switch.height)
            x = switch.right - 8*s if on else switch.left + 8*s
            pg.draw.circle(self.screen, CYAN if on else TEXT, (x, y), round(5.5*s))
        rec = pg.Rect(pad, self._y(532), (width - 8*s)/2, 34*s)
        self._button(rec, "Rec on" if view["recording"] else "Record", "record",
                     enabled=view["status"] == "Ready", active=view["recording"])
        rec.right = self.left - pad
        self._button(rec, "Exit replay" if view["replay"] else "Replay…", "replay")


    def _telemetry(self, row):
        s = self.scale
        left = self.right + round(18*s)
        right = self.screen.get_width() - round(18*s)

        def section(at, label):
            pg.draw.line(self.screen, EDGE, (left, self._y(at-19)), (right, self._y(at-19)))
            self._text(label, left, self._y(at), 15, WHITE, BOLD)

        def pair(at, label, value, color=WHITE):
            self._text(label, left, self._y(at))
            self._text(value, right, self._y(at), 15, color, MONO, "right")

        self._text("Tracking", left, self._y(26), 17, WHITE, BOLD)
        if not row["visible"] and row["state"] != "EDITING":
            self._text("Evaluator", right, self._y(26), 13, MUTED, BOLD, "right")
        for x, key, unit, label, ink in (
            (left, "distance", " m", "Distance", CYAN),
            ((left+right)//2 + 4*s, "following_pct", "%", "Following", WHITE),
        ):
            self._text(label, x, self._y(55), 13, MUTED, BOLD)
            self._text(_number(row[key], unit), x, self._y(80), 24, ink, MONO)
        pair(110, "Desired distance", _number(row["desired"], " m"))
        pair(132, "Absolute error", _number(row["error"], " m", 3))
        pair(154, "Running MAE", _number(row["mae"], " m", 3))
        section(190, "Motion")
        v_col = right - round(82*s)
        self._text("m/s", v_col, self._y(190), 13, MUTED, MONO, "right")
        self._text("rad/s", right, self._y(190), 13, MUTED, MONO, "right")
        for index, (key, label) in enumerate((
            ("target_command", "Target"), ("classical", "Classical"),
            ("residual", "SAC residual"), ("proposed", "Proposed"), ("executed", "Executed"),
        )):
            y = self._y(216 + 22*index)
            self._text(label, left, y)
            ink = {"executed": CYAN, "target_command": AMBER}.get(key, WHITE)
            values = row[key] if row[key] is not None else (None, None)
            for x, value in zip((v_col, right), values):
                self._text(_number(value, "", 3), x, y, 15, ink, MONO, "right")
        section(340, "Safety")
        if row["collisions"]:
            flag, color = "Collision", RED
        elif row["boundaries"]:
            flag, color = "Boundary violation", RED
        elif row["emergency"]:
            flag, color = "Emergency stop", RED
        elif row["unresolved"]:
            flag, color = "Unresolved", RED
        elif row["intervention"]:
            flag, color = "Intervention", AMBER
        else:
            flag, color = ("Clear", GREEN) if row["step"] else ("Ready", MUTED)
        self._text(flag, right, self._y(340), 14, color, BOLD, "right")
        mode = {"classical_fallbacks": "classical", "emergency_stops": "stop"}.get(
            row["mode"], row["mode"].replace("_", " ")
        )
        pair(366, "Filter decision", mode or "—")
        pair(388, "Min. clearance", _number(row["min_clearance"], " m", 3))
        pair(410, "Interventions", row["interventions"])
        pair(432, "Unresolved", row["unresolved_count"])
        pair(454, "Collisions", row["collisions"], RED if row["collisions"] else WHITE)
        pair(476, "Boundary violations", row["boundaries"], RED if row["boundaries"] else WHITE)
        section(512, "Timing")
        period = _number(row["period_ms"], precision=1)
        self._text(f"Tick {period} / 100 ms", right, self._y(512), 13, MUTED, MONO, "right")
        pair(534, "Inference / step", " / ".join(_number(row[key]) for key in
                                                  ("inference_ms", "step_ms")) + " ms")
        pair(556, "Missed deadlines", row["missed"], AMBER if row["missed"] else WHITE)

    def _grid(self):
        rect = self.arena
        pg.draw.rect(self.screen, "#0c1926", rect)
        for i in range(11):
            x, y = self._point((i, i))
            ink = EDGE if i in (0, 5, 10) else "#192c3e"
            pg.draw.line(self.screen, ink, (x, rect.top), (x, rect.bottom))
            pg.draw.line(self.screen, ink, (rect.left, y), (rect.right, y))
            self._text(i, rect.left - 8*self.scale, y, 12, MUTED, MONO, "right")
            self._text(i, x, rect.bottom + 12*self.scale, 12, MUTED, MONO, "centerx")
        for i in range(1, 10):
            for j in range(1, 10):
                pg.draw.circle(self.screen, "#334a60", self._point((i, j)), 1)

    def _obstacle(self, obstacle):
        xy = self._point(obstacle["xy"])
        radius = round(obstacle["radius"] * self.unit)
        x, y = xy
        moving = obstacle["moving"]
        ink = PINK if moving else "#94a9be"
        pg.draw.circle(self.screen, "#4a375e" if moving else "#33465a", xy, radius)
        # Parallel chords clipped to the obstacle's circular footprint.
        for offset in range(0, radius, max(4, round(5*self.scale))):
            half = sqrt(radius**2 - offset**2) / sqrt(2)
            for sign in ((1, -1) if offset else (1,)):
                shift = sign * offset / sqrt(2)
                pg.draw.aaline(self.screen, "#806697" if moving else "#516780",
                               (x+shift-half, y+shift+half), (x+shift+half, y+shift-half))
        pg.draw.circle(self.screen, ink, xy, radius, 2)
        if moving:
            vx, vy = obstacle["velocity"]
            length = max(1e-8, sqrt(vx**2+vy**2))
            self._arrow(xy, vx/length, -vy/length, radius, ink)

    def _arrow(self, xy, dx, dy, radius, color):
        x, y = xy
        shaft = radius + 10*self.scale
        end = x + shaft*dx, y + shaft*dy
        base = shaft - 6*self.scale
        pg.draw.line(self.screen, color, xy, end, 2)
        tips = [(x + base*dx + sign*dy*4*self.scale, y + base*dy - sign*dx*4*self.scale)
                for sign in (1, -1)]
        pg.draw.polygon(self.screen, color, [end, *tips])

    def _robot(self, pose, radius, ink, heading, ghost=False):
        center = self._point(pose)
        r = round(self.unit * radius)
        if ghost:
            bounds = pg.Rect(0, 0, 2*r, 2*r)
            bounds.center = center
            for i in range(8):
                pg.draw.arc(self.screen, ink, bounds, i*pi/4, i*pi/4+0.5, 2)
        else:
            pg.draw.circle(self.screen, BACKGROUND, center, r + 2)
            pg.draw.circle(self.screen, ink, center, r)
            pg.draw.circle(self.screen, BACKGROUND, center, round(r * .68))
        pg.draw.circle(self.screen, ink, center, round(2*self.scale))
        if heading:
            self._arrow(center, cos(pose[2]), -sin(pose[2]), r, ink)

    def _trail(self, points, ink):
        path = [self._point(p) for p in points]
        if len(path) > 1:
            pg.draw.lines(self.screen, ink, False, path, 2)

    def _draw_world(self, view):
        row = view["row"]
        layers = view["layers"]
        visible = row["visible"] or view["status"] == "Editing"
        truth = visible or layers["Truth"]
        target, follower = row["target"], row["follower"]
        self._grid()
        old_clip = self.screen.get_clip()
        self.screen.set_clip(self.arena)
        if layers["Band"]:
            r = round(row["desired"] * self.unit)
            margin = round(.2 * self.unit)
            center = self._point(follower)
            pg.draw.circle(self.screen, "#103341", center, r + margin, 2*margin)
            for radius in (r - margin, r + margin):
                pg.draw.circle(self.screen, "#246076", center, radius, 1)
        if layers["LiDAR"]:
            x, y = self._point(follower)
            for i, distance in enumerate(row["scan"]):
                angle = follower[2] - pi + i*2*pi/35
                end = x + self.unit*distance*cos(angle), y - self.unit*distance*sin(angle)
                pg.draw.aaline(self.screen, "#205264", (x, y), end)
                if distance < 6:
                    pg.draw.circle(self.screen, "#5fa8ad", end, 2)
        if layers["Trails"]:
            self._trail(view["follower_trail"], CYAN)
            if layers["Truth"]:
                self._trail(view["target_trail"], AMBER)
            elif "measured_trail" in view:
                # A detection gap must not become a straight line on reacquisition.
                for detected, segment in groupby(view["measured_trail"], lambda p: p is not None):
                    if detected:
                        self._trail(segment, AMBER)
            elif visible:
                self._trail(view["target_trail"], AMBER)
        for obstacle in view["objects"]:
            self._obstacle(obstacle)
        if truth:
            self._robot(target, .25, AMBER, layers["Headings"], ghost=not visible)
        if layers["Estimate"] and not visible and row["estimate"] is not None:
            self._robot(row["estimate"], .25, PINK, False, ghost=True)
        if row["intervention"]:
            pg.draw.circle(self.screen, RED if row["emergency"] else AMBER,
                           self._point(follower), round(.20*self.unit + 15*self.scale), 2)
        self._robot(follower, .20, CYAN, layers["Headings"])
        self.screen.set_clip(old_clip)


    def _canvas(self, view):
        row = view["row"]
        s = self.scale
        x = (self.left + self.right) // 2
        side = min(self.bottom - self.top - round(125*s), self.right - self.left - round(69*s))
        self.arena = pg.Rect(0, 0, side, side)
        self.arena.midtop = (x, self.top + round(41*s))
        self.unit = side / 10
        self._draw_world(view)
        state = row["state"].replace("_", " ").title()
        visible = row["visible"] or view["status"] == "Editing"
        sight = "Visible" if visible else "Occluded"
        if visible and not row["confirmed"]:
            sight = "Confirming"
        if view["status"] == "Editing":
            sight = "Start pose"
        self._text(f"Target  ·  {sight}", self.arena.left, self.top + 18*s, 14,
                   GREEN if row["confirmed"] else AMBER, BOLD)
        self._text(state, self.arena.right, self.top + 18*s, 14, WHITE, BOLD, "right")
        legend = [("Follower", CYAN)]
        if visible or view["layers"]["Truth"]:
            legend.append(("Target" if visible else "Hidden truth", AMBER))
        if not visible and view["layers"]["Estimate"] and row["estimate"] is not None:
            legend.append(("Estimate", PINK))
        if any(not obj["moving"] for obj in view["objects"]):
            legend.append(("Obstacle", MUTED))
        if any(obj["moving"] for obj in view["objects"]):
            legend.append(("Mover", PINK))
        legend.append(("1 m grid", MUTED))
        font = _font(UI, round(13*s))
        widths = [font.size(label)[0] + 32*s for label, _ in legend]
        start = x - sum(widths)/2
        y = self.bottom - 46*s
        for (label, ink), width in zip(legend, widths):
            if label == "1 m grid":
                pg.draw.rect(self.screen, ink, (start, y-5*s, 10*s, 10*s), 1)
            else:
                pg.draw.circle(self.screen, ink, (start+5*s, y), round(4*s))
            self._text(label, start+16*s, y, 13, TEXT)
            start += width
        termination = row["termination"].replace("_", " ").capitalize()
        message = termination or view["message"]
        self._text(message, x, self.bottom - 18*s, 14, RED if termination else AMBER,
                   BOLD, "centerx", self.right - self.left - 24*s)

    def _y(self, at):
        return round(self.top + at*(self.bottom-self.top) / 580)

    def draw(self, surface, view):
        self.screen = surface
        self.buttons.clear()
        self.cursor = pg.mouse.get_pos()
        width, height = surface.get_size()
        s = self.scale = min(width/1100, height/680, 1.45)
        self.left = round(max(width*.205, 235*s))
        self.right = width - round(max(width*.25, 282*s))
        self.top = round(60*s)
        self.bottom = height - round(40*s)
        surface.fill(PANEL)
        pg.draw.rect(surface, BACKGROUND, (self.left, self.top, self.right - self.left,
                                          self.bottom - self.top))
        for y in (self.top, self.bottom):
            pg.draw.line(surface, EDGE, (0, y), (width, y))
        for x in (self.left, self.right):
            pg.draw.line(surface, EDGE, (x, self.top), (x, self.bottom))
        self._header(view)
        self._setup(view)
        self._telemetry(view["row"])
        self._canvas(view)
        self._footer(view)
