#!/usr/bin/env python3

import numpy as np
import csv

raw_gt = np.genfromtxt('registered_poses.csv', delimiter=',')
print(raw_gt.shape)
tum_gt = np.zeros(shape=(raw_gt.shape[0], raw_gt.shape[1]-1))
print(tum_gt.shape)

i = 0
for row in raw_gt:
    row_tum = np.zeros(shape=raw_gt.shape[1]-1)
    row_tum[0] = row[0] + (row[1] * 1e-9)
    row_tum[1] = row[2]
    row_tum[2] = row[3]
    row_tum[3] = row[4]
    row_tum[4] = row[5]
    row_tum[5] = row[6]
    row_tum[6] = row[7]
    row_tum[7] = row[8]

    tum_gt[i] = row_tum
    i = i+1

np.savetxt('gt_tum.csv', tum_gt, delimiter=' ', fmt='%10.10f')