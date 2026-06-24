"""
Go2 Extreme Demo — 6-act showcase of high-difficulty acrobatic motions.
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
    print("║  Go2 Extreme Routine 🤸‍♂️                        ║")
    print("╚══════════════════════════════════════════════════╝")

    input("\n⌨  Press Enter to begin...\n")

    # Section 1 — High Jump
    print("─── Section 1: High Jump ───")
    go2.high_jump()

    # Section 2 — Gallop
    print("\n─── Section 2: Gallop ───")
    go2.gallop(num_strides=6)

    # Section 3 — Vault
    print("\n─── Section 3: Vault ───")
    go2.vault()

    # Section 4 — Backflip
    print("\n─── Section 4: Backflip ───")
    go2.backflip()

    # Section 5 — Handstand
    print("\n─── Section 5: Handstand ───")
    go2.handstand()

    # Section 6 — Side Rolls
    print("\n─── Section 6: Side Rolls ───")
    go2.side_roll('left')
    go2.side_roll('right')

    # Finale
    print("\n─── Finale ───")
    go2.stand()
    go2.bow()

    print("\n✅ Extreme routine complete! 💪")
