import numpy as np
import pandas as pd
from scripts.audit_sweep_contacts import contacts

FP = dict(x_min=-1., x_max=3., y_min=-1., y_max=1.)


def test_touching_is_contact_but_positive_gap_is_clear():
    ego=pd.Series(dict(x=0.,y=0.,yaw=0.))
    objects=pd.DataFrame(dict(x=[4.,4.001,0.],y=[0.,0.,4.],yaw=0.,length=2.,width=2.))
    assert contacts(ego,objects,FP).tolist()==[True,False,False]


def test_rotated_crossing_boxes_and_common_frame_transform():
    ego=pd.Series(dict(x=0.,y=0.,yaw=0.))
    objects=pd.DataFrame(dict(x=[2.,5.],y=[1.5,4.],yaw=np.pi/2,length=4.,width=.5))
    expected=contacts(ego,objects,FP)
    assert expected.tolist()==[True,False]
    angle=.731
    rotation=np.array([[np.cos(angle),-np.sin(angle)],[np.sin(angle),np.cos(angle)]])
    objects[['x','y']]=objects[['x','y']].to_numpy()@rotation.T+[11.,-7.]
    objects.yaw+=angle
    ego=pd.Series(dict(x=11.,y=-7.,yaw=angle))
    np.testing.assert_array_equal(contacts(ego,objects,FP),expected)


def test_empty_truth_has_no_contacts():
    objects=pd.DataFrame(columns=['x','y','yaw','length','width'],dtype=float)
    assert contacts(pd.Series(dict(x=0.,y=0.,yaw=0.)),objects,FP).shape==(0,)
