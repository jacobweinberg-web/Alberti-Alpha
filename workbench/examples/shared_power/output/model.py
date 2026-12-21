from tcad.gear_trains import CompoundTrain


def build():
    train = CompoundTrain(
        module_mm=1, face_mm=5, bore_mm=5, backlash_mm=0,
        driver=18, driven=36, pinion=18, output=36,
    )
    return train.part("output")
