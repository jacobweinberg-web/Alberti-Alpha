from tcad.gears import SpurPair


def build():
    pair = SpurPair(driver=18, driven=36, module_mm=1, face_mm=5, bore_mm=5, backlash_mm=0)
    return pair.gear(driven=False)
