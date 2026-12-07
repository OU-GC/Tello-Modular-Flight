# ==================== Feature: combo ====================
# Sequence: take off first if still on the ground, then rise 30 cm, spin one full turn, flip forward, flip back, descend 30 cm, and hover at the end

COMBO_MIN_BATTERY = 50   # the combo includes flips, which the Tello refuses below 50% battery
COMBO_STEPS = ['up 30', 'cw 360', 'flip f', 'flip b', 'down 30']  # SDK action commands run in order

def combo_do():
    if not battery_ok(COMBO_MIN_BATTERY, 'run the combo'):
        return
    ensure_flying()
    for cmd in COMBO_STEPS:
        step(cmd)

register('combo', actions=[action('8', 'combo', 'combo', combo_do)])
# ==================== End of combo ====================
