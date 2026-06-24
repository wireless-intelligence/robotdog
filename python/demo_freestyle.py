"""
Go2 Freestyle Demo — 6-act showcase of expressive motion primitives.
"""

import sys
from unitree_sdk2py.core.channel import ChannelFactoryInitialize

from go2_motion_library import Go2MotionController

if __name__ == "__main__":
    if len(sys.argv) < 2:
        ChannelFactoryInitialize(1, "lo")
    else:
        ChannelFactoryInitialize(0, sys.argv[1])

    go2 = Go2MotionController()

    print("╔══════════════════════════════════════════════════╗")
    print("║     Go2 Freestyle — Motion Showcase 🎭         ║")
    print("╚══════════════════════════════════════════════════╝")

    input("\n⌨  Press Enter to begin...\n")

    # Act 1 — Greetings
    print("─── Act 1: Greetings ───")
    go2.stand()
    go2.bow()
    go2.wave_left()
    go2.wave_right()

    # Act 2 — Locomotion
    print("\n─── Act 2: Locomotion ───")
    go2.trot(num_steps=6)
    go2.moonwalk(steps=3)

    # Act 3 — Vertical
    print("\n─── Act 3: Vertical ───")
    go2.jump()
    go2.stretch()

    # Act 4 — Dance
    print("\n─── Act 4: Dance ───")
    go2.dance_shimmy(cycles=3)
    go2.dance_twist(cycles=3)
    go2.spin(num_revolutions=1)
    go2.wiggle_butt(cycles=3)

    # Act 5 — Theatrics
    print("\n─── Act 5: Theatrics ───")
    go2.play_dead()
    go2.sit()

    # Act 6 — Finale
    print("\n─── Act 6: Finale ───")
    go2.stand()
    go2.bow()

    print("\n✅ Freestyle routine complete! 🎉")
