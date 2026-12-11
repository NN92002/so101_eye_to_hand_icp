"""Open the SO-101 scene in Isaac Sim and jog the end effector with the keyboard."""

import argparse
import asyncio
from time import monotonic


class SceneArm:
    def __init__(self, stage):
        from pxr import UsdGeom
        from robot import Robot

        self.stage = stage
        self.robot = Robot()
        self.angles = dict.fromkeys(self.robot.movable, 0.0)
        self.transforms = {}
        for name in self.robot.visuals:
            prim = stage.GetPrimAtPath(f"/World/SO101/{name}")
            ops = UsdGeom.Xformable(prim).GetOrderedXformOps()
            self.transforms[name] = ops[0]

    def move(self, axis, distance):
        from pxr import Gf, Usd
        from cartesian_jog import jog

        solution = jog(self.robot, self.angles, axis, distance)
        if solution is None:
            return False
        angles = {**self.angles, **solution}
        poses = self.robot.link_poses(angles)
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            for name, op in self.transforms.items():
                op.Set(Gf.Matrix4d(poses[name].T.tolist()))
        self.angles = angles
        return True

    def coordinates(self):
        from cartesian_jog import position

        x, y, z = position(self.robot, self.angles) * 1000
        return f"Base XYZ (mm)  X {x:+.2f}   Y {y:+.2f}   Z {z:+.2f}"


def run_viewer(app, stage, step_mm):
    import carb.input
    import omni.appwindow
    import omni.kit.viewport.utility
    import omni.ui as ui
    from cartesian_jog import KEYS

    arm = SceneArm(stage)
    panel = ui.Window("SO-101 Keyboard Control", width=360, height=115)
    with panel.frame:
        with ui.VStack(spacing=4):
            coordinates = ui.Label(arm.coordinates())
            ui.Label(f"W/S: +X/-X   A/D: +Y/-Y   R/F: +Z/-Z   ({step_mm:g} mm)")
            status = ui.Label("Preparing viewport and compiling RTX shaders…")

    bindings = {getattr(carb.input.KeyboardInput, key.upper()): move for key, move in KEYS.items()}
    next_move = 0.0

    def on_key(event):
        nonlocal next_move
        movement = bindings.get(event.input)
        if movement is None:
            return True
        if event.type in (carb.input.KeyboardEventType.KEY_PRESS, carb.input.KeyboardEventType.KEY_REPEAT):
            now = monotonic()
            if now >= next_move:
                next_move = now + 0.1
                axis, sign = movement
                moved = arm.move(axis, sign * step_mm / 1000)
                coordinates.text = arm.coordinates()
                status.text = "Step applied" if moved else "Step rejected: joint limits or unreachable target"
        return False

    input_interface = carb.input.acquire_input_interface()
    keyboard = omni.appwindow.get_default_app_window().get_keyboard()
    subscription = input_interface.subscribe_to_keyboard_events(keyboard, on_key)

    async def prepare_viewport():
        import omni.kit.app

        kit_app = omni.kit.app.get_app()
        viewport, window = omni.kit.viewport.utility.get_active_viewport_and_window()
        while viewport is None:
            await kit_app.next_update_async()
            viewport, window = omni.kit.viewport.utility.get_active_viewport_and_window()
        window.visible = True
        viewport.camera_path = "/World/OverviewCamera"
        viewport.updates_enabled = True
        await viewport.wait_for_rendered_frames()
        status.text = "Ready"
        print("SO-101 viewport rendered. W/S: X, A/D: Y, R/F: Z.", flush=True)

    viewport_task = asyncio.ensure_future(prepare_viewport())
    try:
        while app.is_running():
            app.update()
            if viewport_task.done():
                viewport_task.result()
    finally:
        viewport_task.cancel()
        input_interface.unsubscribe_to_keyboard_events(keyboard, subscription)
        panel.destroy()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", required=True)
    parser.add_argument("--portable-root", required=True)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--step-mm", type=float, default=2.0)
    args = parser.parse_args()
    if not 0.5 <= args.step_mm <= 5:
        parser.error("--step-mm must be between 0.5 and 5")

    from isaacsim import SimulationApp

    if not args.headless:
        print("Starting Isaac Sim. The first RTX shader compilation can delay the 3D view.", flush=True)
    app = SimulationApp({
        "headless": args.headless,
        "open_usd": args.scene,
        "extra_args": ["--portable-root", args.portable_root],
    })
    try:
        import omni.usd

        stage = omni.usd.get_context().get_stage()
        if stage is None or not stage.GetPrimAtPath("/World/SO101"):
            raise RuntimeError(f"Unable to open the SO-101 stage: {args.scene}")
        if args.headless:
            app.update()
        else:
            run_viewer(app, stage, args.step_mm)
    finally:
        app.close()


if __name__ == "__main__":
    main()
