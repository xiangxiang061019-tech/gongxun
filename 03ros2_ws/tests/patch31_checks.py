"""V3.1 end-to-end regressions, driven by deploy/qualify.py --only patch31."""


def run(folder):
    import partial_rings
    import patch_motion
    import patch_io
    import patch_services

    report = {}
    for case in (patch_motion, partial_rings, patch_io, patch_services):
        where = folder / case.__name__
        where.mkdir()
        report[case.__name__] = case.run(where)
        print("PASS", case.__name__, flush=True)
    return report


def installed(folder):
    """Use the installed packages, real Linux futex calls and Unix signals."""
    import patch_io
    import patch_services

    folder.mkdir()
    return dict(
        frames=patch_io.ring_close(folder),
        usb=patch_io.usb(folder),
        signals=patch_services.headless(),
        zero_monitors=patch_services.zero_monitors(),
        xrandr=patch_services.screen_layout(),
        health=patch_services.health(folder),
        ports=patch_services.ports(),
    )
