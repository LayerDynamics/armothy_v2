"""Exercise the color decision independently of the fixture and its score."""
import numpy as np
import pytest
from vision_tasks import Challenge
from oh4_rgb import locate_color
from h4_place import run


def test_sorting_destination_is_observed_not_fixture():
    for case in ('sort_green','sort_red'):
        task = Challenge(case)
        assert task.destination('green') == (244,-240,8)
        assert task.destination('red') == (196,-240,8)
        with pytest.raises(KeyError):
            task.destination('blue')


def test_green_is_distinct_from_neighbor_and_yellow_jaw():
    im = np.zeros((80,80,3),np.uint8)
    im[25:40,25:40]=[57,185,120]
    im[25:40,32:35]=[234,186,22]
    im[50:63,44:58]=[224,56,51]
    assert locate_color(im,[32,32],'green',held=True)[0]=='matched'
    assert locate_color(im,[32,32],'red',held=True)[0]=='displaced'
    assert locate_color(im,[32,32],'green')[0]=='ambiguous'


def test_tray_bounds():
    for bad in ([220,-240,9],[290,-240,8],[220,-185,8],[np.nan,-240,8]):
        with pytest.raises(ValueError,match='outside tray'):
            run(0,0,destination=bad)
