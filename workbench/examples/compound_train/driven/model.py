from tcad.gear_trains import CompoundTrain

def build():
    train = CompoundTrain(**{'module_mm': 1.0, 'face_mm': 5.0, 'bore_mm': 5.0, 'backlash_mm': 0.1, 'driver': 18, 'driven': 36, 'pinion': 18, 'output': 36})
    return train.part('driven', input_deg=0)
