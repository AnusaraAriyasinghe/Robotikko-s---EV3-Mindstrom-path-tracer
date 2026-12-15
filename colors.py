"""
Name the surface under the colour sensor from one RGB reading.

The rules come from the step 1 calibration (sensor about 1 cm high), average R, G, B:
    black floor (4, 4, 1)      white line (24, 29, 26)    line edge (16, 19, 15)
    blue pad    (4, 9, 22)     red pad    (43, 3, 0)
    yellow pad  (53, 44, 6)    green pad  (30, 53, 30)
Reflection mode can't tell blue (5.0) from the black floor (4.5); RGB can.

Use: colors.classify(*color.rgb())  ->  "BLACK", "WHITE", "BLUE", "RED", "YELLOW" or "GREEN"
("WHITE" also covers the edge of the line and the start area: anything grey.)
"""

PADS = ("GREEN", "RED", "BLUE", "YELLOW")


def classify(r, g, b):
    # BLUE: blue clearly bigger than red and green. (White has blue about equal to red.)
    if b >= 12 and b > 2 * r and b > g + 6:
        return "BLUE"
    # RED: lots of red, almost no green or blue.
    if r >= 25 and g < 15 and b < 15:
        return "RED"
    # YELLOW: red and green both high, almost no blue. (Green has high blue too.)
    if r >= 30 and g >= 25 and b < 15:
        return "YELLOW"
    # GREEN: green clearly bigger than red and blue. (White has green only a bit bigger.)
    if g >= 40 and g > r + 12 and g > b + 12:
        return "GREEN"
    # BLACK: everything dark. (The line edge adds up to about 50, black to about 9.)
    if r + g + b < 20:
        return "BLACK"
    return "WHITE"
