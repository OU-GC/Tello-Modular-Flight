# ==================== Feature: snail-shell flight ====================
# Starts at the center and spirals outward clockwise or counterclockwise; segment n is n cells long, and the drone lands at the end point
# Place the drone at the start point, nose pointing to the right of the start point on the path map
# python main.py --dry-run doesn't connect; it only prints the command list and the path map

SNAIL_CELL = 20          # side length of one cell, in cm, range 20 to 50
SNAIL_SEGMENTS = 10      # number of segments, from the inside out
SNAIL_MIN_BATTERY = 30   # minimum battery before takeoff, in %
SNAIL_CLOCKWISE = True   # True = spiral outward clockwise, False = counterclockwise

assert 20 <= SNAIL_CELL <= 50, 'SNAIL_CELL must be between 20 and 50 cm'
assert SNAIL_SEGMENTS >= 1, 'SNAIL_SEGMENTS must be at least 1'
assert SNAIL_CELL * SNAIL_SEGMENTS <= 500, \
    'The last segment flies SNAIL_CELL x SNAIL_SEGMENTS = %d cm, more than the Tello limit of 500 cm per move' % (SNAIL_CELL * SNAIL_SEGMENTS)

# Build the flight command list: each segment goes forward n cells, then turns 90 degrees, cw for clockwise, ccw for counterclockwise
def snail_plan():
    steps = []
    for n in range(1, SNAIL_SEGMENTS + 1):
        steps.append(('forward', n * SNAIL_CELL))  # segment n goes forward n cells
        if n < SNAIL_SEGMENTS:
            steps.append(('cw' if SNAIL_CLOCKWISE else 'ccw', 90))  # no turn after the last segment
    return steps  # e.g. [('forward', 20), ('cw', 90), ('forward', 40), ...]

# Simulate the path on a grid without connecting; the y axis points down and the nose starts pointing right
def snail_preview():
    steps = snail_plan()
    x, y = 0, 0     # current cell
    dx, dy = 1, 0   # heading: how much x and y change per cell forward; (1, 0) points right
    cells = {(0, 0)}
    for cmd, val in steps:
        print('%-8s %d' % (cmd, val))
        if cmd == 'forward':
            for _ in range(val // SNAIL_CELL):
                x, y = x + dx, y + dy
                cells.add((x, y))
        elif cmd == 'cw':
            dx, dy = -dy, dx  # turn 90 degrees clockwise
        else:
            dx, dy = dy, -dx  # turn 90 degrees counterclockwise
    end = (x, y)

    xs = [c[0] for c in cells]
    ys = [c[1] for c in cells]
    print('\nS=start  E=end  #=flight path')
    for row in range(min(ys), max(ys) + 1):
        line = ''
        for col in range(min(xs), max(xs) + 1):
            if (col, row) == (0, 0):
                line += 'S '
            elif (col, row) == end:
                line += 'E '
            elif (col, row) in cells:
                line += '# '
            else:
                line += '. '
        print(line)

    total = sum(val for cmd, val in steps if cmd == 'forward')
    width = (max(xs) - min(xs) + 1) * SNAIL_CELL
    height = (max(ys) - min(ys) + 1) * SNAIL_CELL
    print('\nTotal flight distance %d cm, area about %d x %d cm' % (total, width, height))

# Take off, fly the whole path, then land
def snail_fly():
    if not battery_ok(SNAIL_MIN_BATTERY, 'fly the snail'):
        return
    print('Battery: %s%%' % tello_state('bat'))
    # On an error along the way, land first and then re-raise the original error for the framework to show; aborting with q and the front being too close count as errors too
    try:
        ensure_flying()
        for cmd, val in snail_plan():
            step('%s %d' % (cmd, val))
        land_now()  # land at the end point once the path is done
    except Exception:
        if me.is_flying:
            land_now()
        raise

register('snail', preview=snail_preview,
         actions=[action('9', 'snail', 'snail-shell flight', snail_fly),
                  action('0', 'path', 'show the snail path (does not fly)', snail_preview, instant=True)])
# ==================== End of snail ====================
