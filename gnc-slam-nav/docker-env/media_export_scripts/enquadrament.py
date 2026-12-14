"""Enquadrament comú G4 (RViz2 TopDownOrtho) i G5 (matplotlib): mateix centre i mateixa escala.

Marc ENU del món (x = Est a la dreta, y = Nord amunt). Imatge 1920x1080 (16:9).
"""
CENTRE_X = 4.25        # m (punt mig entre l'origen i l'objectiu (8,5; 8,5))
CENTRE_Y = 4.25        # m
ALT_M = 12.0           # m visibles en vertical
AMPLE_M = ALT_M * 16 / 9   # 21,33 m en horitzontal
PX_PER_M = 1080 / ALT_M    # 90 px/m (és l'"Scale" de la vista TopDownOrtho de RViz2)

XLIM = (CENTRE_X - AMPLE_M / 2, CENTRE_X + AMPLE_M / 2)
YLIM = (CENTRE_Y - ALT_M / 2, CENTRE_Y + ALT_M / 2)
OBJECTIU = (8.5, 8.5)
