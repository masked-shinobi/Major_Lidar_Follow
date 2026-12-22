"""Run from the project root with python -m apps.interactive_robot_sim."""

import argparse
import os
from pathlib import Path
import sys

os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
import pygame as pg

from .dashboard import Dashboard
from .recording import Replay, SESSIONS
from .session import Session
from .simulation import CONTROLLERS, DEFAULT_CONTROLLER, DEFAULT_SEED, SEEDS
from .worlds import LAYOUTS, scene


def select_recording():
    from tkinter import Tk, filedialog

    parent = Tk()
    try:
        parent.withdraw()
        parent.attributes("-topmost", True)
        return filedialog.askopenfilename(
            parent=parent, title="Open exported session.json",
            initialdir=str(SESSIONS), filetypes=[("Session files", "*.json")])
    finally:
        parent.destroy()


def action(session, name, value):
    if name == "layer":
        session.layers[value] = not session.layers[value]
    elif name == "reset":
        session.reset()
    elif name == "start":
        session.toggle()
    elif name == "edit":
        session.edit()
    elif session.editor:
        session.message = "Finish your layout first"
    elif name == "record" and session.status == "Ready":
        session.recording = not session.recording
        session.message = "Export on reset, end or exit" if session.recording else ""
    elif name == "replay":
        session.pause()
        if session.replay:
            session.configure(layout=session.sim.layout)
        else:
            selected = select_recording()
            if selected:
                replay = Replay(selected)
                session.configure(layout=replay.layout, replay=replay)
                session.message = f"Loaded {len(replay.commands)} commands"
    elif name == "scenario":
        session.configure(layout=scene(value, session.custom))
    elif name in ("seed", "controller"):
        session.configure(**{name: value})


def dispatch(event, session, dashboard):
    if event.type == pg.QUIT:
        return False
    if event.type == pg.WINDOWFOCUSLOST:
        session.pause()
        if session.editor:
            session.editor.dragging = None
    elif event.type == pg.KEYDOWN:
        if event.key == pg.K_ESCAPE:
            return False
        if event.key == pg.K_r:
            session.reset()
        elif event.key == pg.K_p:
            session.toggle()
        elif session.status == "Running" and not session.replay:
            session.keys.press(pg.key.name(event.key))
    elif event.type == pg.KEYUP:
        session.keys.release(pg.key.name(event.key))
    elif event.type == pg.MOUSEBUTTONDOWN:
        button = dashboard.hit(event.pos)
        point = dashboard.world(event.pos)
        if event.button == 1 and button:
            action(session, *button)
        elif session.editor and point and event.button in (1, 3):
            session.message = ""
            session.editor.press(point, remove=event.button == 3)
    elif event.type == pg.MOUSEBUTTONUP and event.button == 1 and session.editor:
        session.editor.release(dashboard.world(event.pos))
    return True


def run(session):
    pg.display.init()
    pg.font.init()
    pg.display.set_caption("Target following  |  Lesson 18A")
    width, height = pg.display.get_desktop_sizes()[0]
    screen = pg.display.set_mode((min(1440, width - 40), min(900, height - 90)), pg.RESIZABLE)
    dashboard = Dashboard()
    clock = pg.time.Clock()
    dirty = True
    while True:
        for event in pg.event.get():
            if event.type == pg.VIDEORESIZE:
                if event.w < 960 or event.h < 560:
                    screen = pg.display.set_mode((max(960, event.w), max(560, event.h)), pg.RESIZABLE)
            try:
                if not dispatch(event, session, dashboard):
                    return
            except (OSError, ValueError) as exc:
                session.pause()
                session.message = str(exc)
                print(exc, file=sys.stderr)
            dirty = True
        if session.tick() or dirty:
            cursor = dashboard.world(pg.mouse.get_pos())
            dashboard.draw(screen, session.view(cursor))
            pg.display.flip()
            dirty = False
        clock.tick(100 if session.status == "Running" else 40)


def main():
    parser = argparse.ArgumentParser(description="Lesson 18A interactive target following")
    parser.add_argument("--scenario", choices=LAYOUTS, default="Multiple static obstacles")
    parser.add_argument("--controller", choices=CONTROLLERS, default=DEFAULT_CONTROLLER)
    parser.add_argument("--seed", type=int, choices=SEEDS, default=DEFAULT_SEED)
    parser.add_argument("--replay", type=Path, help="Session directory or session.json")
    parser.add_argument("--record", action="store_true", help="Arm automatic session exports")
    args = parser.parse_args()
    replay = Replay(args.replay) if args.replay else None
    session = Session(args.scenario, args.controller, args.seed, replay)
    session.recording = args.record
    try:
        run(session)
    finally:
        try:
            session.close()
        finally:
            pg.quit()


if __name__ == "__main__":
    main()
