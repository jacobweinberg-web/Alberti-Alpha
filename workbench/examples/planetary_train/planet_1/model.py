from tcad.gear_trains import PlanetaryTrain

def build():
    train = PlanetaryTrain(**{'module_mm': 1.0, 'face_mm': 5.0, 'bore_mm': 5.0, 'backlash_mm': 0.1, 'sun': 24, 'planet': 24, 'planets': 3})
    return train.part('planet_1', input_deg=0)
