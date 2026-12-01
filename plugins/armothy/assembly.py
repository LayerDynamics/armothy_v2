"""Canonical native assembly fingerprints; collection order is not CAD identity."""
import copy
import json
from jobs import digest


def canonical_signature(signature):
    value=copy.deepcopy(signature)
    key=lambda record:json.dumps(record,sort_keys=True,separators=(',',':'),allow_nan=False)
    # Sort records, retaining duplicates and every field. Never sort coordinate
    # arrays: their positions encode transforms, dimensions and axis directions.
    for component in value.get('components',[]):
        component['bodies']=sorted(component.get('bodies',[]),key=key)
    for collection in ('occurrences','components','joints','motion_links','parameters','feature_health'):
        if collection in value:value[collection]=sorted(value[collection],key=key)
    return value


def assembly_digest(signature):
    return digest(canonical_signature(signature))
