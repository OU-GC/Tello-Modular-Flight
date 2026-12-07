# ==================== Feature: flips ====================
# Sends flip x, where x is l, r, f or b for left, right, forward or back; the drone must be in the air

FLIP_MIN_BATTERY = 50   # the Tello refuses to flip below 50% battery

def flip_do(direction):
    if not me.is_flying:
        print('Take off before flipping')
        return
    if not battery_ok(FLIP_MIN_BATTERY, 'flip'):
        return
    step('flip ' + direction)

register('flip',
         actions=[action('4', 'fl', 'flip left', lambda: flip_do('l')),
                  action('5', 'fr', 'flip right', lambda: flip_do('r')),
                  action('6', 'ff', 'flip forward', lambda: flip_do('f')),
                  action('7', 'fb', 'flip back', lambda: flip_do('b'))])
# ==================== End of flips ====================
