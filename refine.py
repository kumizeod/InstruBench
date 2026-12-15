from capture import *


def refine(im, mask):
    r = max(4, int(min(mask.shape) * 0.045))
    m = (mask > 0).astype("uint8")
    a = cv.distanceTransform(m, cv.DIST_L2, 5)
    b = cv.distanceTransform(1 - m, cv.DIST_L2, 5)
    if a.max() < r or b.max() < r:
        return m
    g = np.where(a > r, 1, np.where(b > r, 0, 2 + m)).astype(np.uint8)
    cv.setRNGSeed(11)
    cv.grabCut(im, g, None, None, None, 4, cv.GC_INIT_WITH_MASK)
    result = g % 2
    n, l, stats, _ = cv.connectedComponentsWithStats(result)
    if n < 2:
        return m
    selected = (l == (1 + np.argmax(stats[1:, 4]))).astype("uint8")
    if (selected & m).sum() / max(1, (selected | m).sum()) < 0.65:
        return m
    return selected
