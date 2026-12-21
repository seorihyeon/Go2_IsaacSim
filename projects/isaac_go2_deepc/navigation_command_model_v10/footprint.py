"""One canonical source for measured geometry, padding and generated Nav2 inputs."""
from pathlib import Path
import json,re
HERE=Path(__file__).resolve().parent
PROFILES=['legacy','measured']

def profiles():
    return json.loads((HERE/'geometry_profiles.json').read_text(encoding='utf-8'))

def configuration(profile):
    assert profile in PROFILES
    return profiles()[profile]

def safety_bounds():
    return configuration('measured')['bounds']

def vertices(bounds):
    xmin,xmax,ymin,ymax=bounds
    return [[xmax,ymax],[xmax,ymin],[xmin,ymin],[xmin,ymax]]

def nav_parameters(profile):
    config=configuration(profile)
    text=(HERE/'nav2.yaml').read_text(encoding='utf-8')
    text,n=re.subn(r"(?m)^(\s*footprint: ).*$",lambda m:m[1]+"'"+json.dumps(vertices(config['bounds']))+"'",text)
    assert n==2,'Both costmaps must use the same shape'
    text,n=re.subn(r'(?m)^(\s*footprint_padding: ).*$',lambda m:m[1]+str(config['padding_m']),text)
    assert n==2,'Both costmaps must use the same padding'
    return text
