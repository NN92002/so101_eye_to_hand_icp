"""Open the exported scene in Isaac Sim's GUI."""

import argparse

from isaacsim import SimulationApp


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--scene", required=True)
    parser.add_argument("--portable-root", required=True)
    parser.add_argument("--headless", action="store_true")
    args = parser.parse_args()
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
            import omni.kit.viewport.utility
            viewport = omni.kit.viewport.utility.get_active_viewport()
            if viewport is not None:
                viewport.camera_path = "/World/FixedCamera"
            while app.is_running():
                app.update()
    finally:
        app.close()


if __name__ == "__main__":
    main()
