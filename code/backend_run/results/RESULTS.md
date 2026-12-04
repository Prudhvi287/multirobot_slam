# Results on this machine

## Phase 0 baselines
{
 "kitti": {
  "n_inter": 4,
  "chain": {
   "cost": 2605.958460315611,
   "ate": 11.207990892355172
  },
  "lm": {
   "cost": 24.439226298819122,
   "ate": 16.376307114985934,
   "iters": 6,
   "sec": 0.2268080711364746
  },
  "gnc": {
   "cost": 763.3257235819485,
   "ate": 11.529108686251185,
   "sec": 1.1736249923706055,
   "inter_weights": [
    1.0,
    1.0,
    1.0,
    0.0
   ]
  }
 },
 "graco": {
  "n_inter": 39,
  "chain": {
   "cost": 9874215.379450224,
   "ate": 43.7302586831248
  },
  "lm": {
   "cost": 1034.454860813073,
   "ate": 21.997327759833013,
   "iters": 6,
   "sec": 0.16393375396728516
  },
  "gnc": {
   "cost": 10447.090357070743,
   "ate": 19.052609314223524,
   "sec": 4.170941114425659,
   "inter_weights": [
    0.0,
    0.0,
    0.0,
    0.0,
    0.0,
    0.0,
    1.0,
    1.0,
    0.0,
    1.0,
    0.0,
    0.0,
    1.0,
    1.0,
    0.0,
    1.0,
    0.0,
    1.0,
    1.0,
    1.0,
    1.0,
    0.0,
    0.0,
    0.0,
    0.0,
    1.0,
    1.0,
    0.0,
    0.0,
    0.0,
    1.0,
    1.0,
    0.0,
    1.0,
    0.0,
    1.0,
    1.0,
    1.0,
    0.0
   ]
  }
 }
}

## Phase 2b (known-inlier harness, GNC after filter)
Traceback (most recent call last):
  File "/media/prudhvi/Skyeris/multirobot_slam/backend_run/results/../sum2b.py", line 3, in <module>
    rows=json.load(open(f'out_phase2b_{n}.json'))
FileNotFoundError: [Errno 2] No such file or directory: 'out_phase2b_kitti.json'

## Phase 4 (real GNC config: starts)
kitti
 k= 0 chain   n= 1 ate_med  16.38 inter_kept_med    4/4 local_dropped_med   0 cost_end_med       24.4 agree_w_chain 1/1 sec 3.3
 k= 0 raw     n= 1 ate_med  27.76 inter_kept_med    4/4 local_dropped_med   1 cost_end_med      763.3 agree_w_chain 0/1 sec 8.7
 k= 0 stage1  n= 1 ate_med  16.38 inter_kept_med    4/4 local_dropped_med   0 cost_end_med       24.4 agree_w_chain 1/1 sec 3.5
 k= 1 chain   n= 3 ate_med  88.42 inter_kept_med    5/5 local_dropped_med   2 cost_end_med  3792592.9 agree_w_chain 3/3 sec 16.8
 k= 1 raw     n= 3 ate_med  88.34 inter_kept_med    5/5 local_dropped_med   2 cost_end_med  1765145.0 agree_w_chain 0/3 sec 20.5
 k= 1 stage1  n= 3 ate_med  88.42 inter_kept_med    5/5 local_dropped_med   2 cost_end_med  3063221.9 agree_w_chain 2/3 sec 12.4
 k= 2 chain   n= 3 ate_med 110.00 inter_kept_med    5/6 local_dropped_med   3 cost_end_med  4308556.9 agree_w_chain 3/3 sec 26.3
 k= 2 raw     n= 3 ate_med 110.81 inter_kept_med    5/6 local_dropped_med   3 cost_end_med  4334625.1 agree_w_chain 0/3 sec 21.5
 k= 2 stage1  n= 3 ate_med 110.00 inter_kept_med    5/6 local_dropped_med   2 cost_end_med  3373821.5 agree_w_chain 2/3 sec 22.3
 k= 4 chain   n= 3 ate_med 129.89 inter_kept_med    6/8 local_dropped_med   4 cost_end_med  7824568.6 agree_w_chain 3/3 sec 30.9
 k= 4 raw     n= 3 ate_med 131.24 inter_kept_med    6/8 local_dropped_med   3 cost_end_med  7913836.2 agree_w_chain 0/3 sec 37.5
 k= 4 stage1  n= 3 ate_med 129.96 inter_kept_med    6/8 local_dropped_med   3 cost_end_med  4357185.0 agree_w_chain 1/3 sec 36.7
graco
 k= 0 chain   n= 1 ate_med  20.50 inter_kept_med   24/39 local_dropped_med   5 cost_end_med    10305.9 agree_w_chain 1/1 sec 3.9
 k= 0 raw     n= 1 ate_med  20.50 inter_kept_med   24/39 local_dropped_med   5 cost_end_med    10306.0 agree_w_chain 1/1 sec 5.8
 k= 0 stage1  n= 1 ate_med  20.50 inter_kept_med   24/39 local_dropped_med   4 cost_end_med     9881.6 agree_w_chain 1/1 sec 2.7
 k= 5 chain   n= 3 ate_med  43.71 inter_kept_med   28/44 local_dropped_med  12 cost_end_med  2776555.8 agree_w_chain 3/3 sec 17.6
 k= 5 raw     n= 3 ate_med  44.23 inter_kept_med   27/44 local_dropped_med  10 cost_end_med  8382584.8 agree_w_chain 0/3 sec 20.9
 k= 5 stage1  n= 3 ate_med  43.68 inter_kept_med   27/44 local_dropped_med   9 cost_end_med  2704275.0 agree_w_chain 1/3 sec 16.0
 k=10 chain   n= 3 ate_med  75.31 inter_kept_med   32/49 local_dropped_med  16 cost_end_med  3811613.0 agree_w_chain 3/3 sec 14.4
 k=10 raw     n= 3 ate_med  74.51 inter_kept_med   33/49 local_dropped_med  15 cost_end_med  3441146.2 agree_w_chain 0/3 sec 25.1
 k=10 stage1  n= 3 ate_med  74.76 inter_kept_med   33/49 local_dropped_med  16 cost_end_med  6508168.2 agree_w_chain 0/3 sec 26.7
 k=20 chain   n= 3 ate_med 116.06 inter_kept_med   41/59 local_dropped_med  34 cost_end_med 67542585.9 agree_w_chain 3/3 sec 29.9
 k=20 raw     n= 3 ate_med 116.10 inter_kept_med   42/59 local_dropped_med  35 cost_end_med 33080609.1 agree_w_chain 0/3 sec 30.9
 k=20 stage1  n= 3 ate_med 115.72 inter_kept_med   42/59 local_dropped_med  34 cost_end_med 44661560.6 agree_w_chain 0/3 sec 26.1

## Phase 4c (real GNC config: filter then GNC)
kitti
 k= 1 PCM_eps100 n=3 prec 1.00 rec 1.00 | gnc_ok  2/3 ate_med  16.41 dev_med   1.26 gnc_sec   3.5
 k= 1 PCM_eps20  n=3 prec 1.00 rec 0.75 | gnc_ok  1/3 ate_med  11.53 dev_med  14.28 gnc_sec   0.7
 k= 1 S1GNC_s50  n=3 prec 1.00 rec 0.75 | gnc_ok  0/3 ate_med  11.53 dev_med  14.28 gnc_sec   0.7
 k= 1 none       n=3 prec 0.80 rec 1.00 | gnc_ok  0/3 ate_med 122.62 dev_med 292.85 gnc_sec  12.7
 k= 2 PCM_eps100 n=3 prec 1.00 rec 1.00 | gnc_ok  1/3 ate_med  27.91 dev_med  18.48 gnc_sec   5.8
 k= 2 PCM_eps20  n=3 prec 1.00 rec 0.75 | gnc_ok  0/3 ate_med  11.53 dev_med  14.28 gnc_sec   0.7
 k= 2 S1GNC_s50  n=3 prec 1.00 rec 0.75 | gnc_ok  0/3 ate_med  11.53 dev_med  14.28 gnc_sec   0.7
 k= 2 none       n=3 prec 0.67 rec 1.00 | gnc_ok  0/3 ate_med 126.10 dev_med 224.27 gnc_sec  20.3
 k= 4 PCM_eps100 n=3 prec 1.00 rec 1.00 | gnc_ok  3/3 ate_med  16.41 dev_med   1.26 gnc_sec   3.5
 k= 4 PCM_eps20  n=3 prec 1.00 rec 0.83 | gnc_ok  3/3 ate_med  16.40 dev_med   1.19 gnc_sec   3.5
 k= 4 S1GNC_s50  n=3 prec 1.00 rec 0.75 | gnc_ok  0/3 ate_med  11.53 dev_med  14.28 gnc_sec   0.7
 k= 4 none       n=3 prec 0.50 rec 1.00 | gnc_ok  0/3 ate_med 177.97 dev_med 329.53 gnc_sec  35.2
graco
 k= 5 PCM_eps100 n=3 prec 0.95 rec 0.98 | gnc_ok  0/3 ate_med  45.96 dev_med  59.38 gnc_sec   8.5
 k= 5 PCM_eps20  n=3 prec 1.00 rec 0.74 | gnc_ok  0/3 ate_med  19.72 dev_med   9.78 gnc_sec   2.6
 k= 5 S1GNC_s50  n=3 prec 1.00 rec 0.56 | gnc_ok  2/3 ate_med  20.89 dev_med   2.23 gnc_sec   3.1
 k= 5 none       n=3 prec 0.89 rec 1.00 | gnc_ok  0/3 ate_med  94.38 dev_med 177.48 gnc_sec  23.7
 k=10 PCM_eps100 n=3 prec 0.93 rec 0.95 | gnc_ok  0/3 ate_med  30.18 dev_med  45.92 gnc_sec   8.1
 k=10 PCM_eps20  n=3 prec 1.00 rec 0.76 | gnc_ok  0/3 ate_med  19.28 dev_med   9.56 gnc_sec   2.5
 k=10 S1GNC_s50  n=3 prec 0.98 rec 0.54 | gnc_ok  1/3 ate_med  20.10 dev_med   8.17 gnc_sec   3.5
 k=10 none       n=3 prec 0.80 rec 1.00 | gnc_ok  0/3 ate_med 126.50 dev_med 238.01 gnc_sec  29.8
 k=20 PCM_eps100 n=3 prec 0.87 rec 0.94 | gnc_ok  0/3 ate_med  48.68 dev_med  67.59 gnc_sec   8.8
 k=20 PCM_eps20  n=3 prec 1.00 rec 0.75 | gnc_ok  0/3 ate_med  19.77 dev_med   9.03 gnc_sec   2.3
 k=20 S1GNC_s50  n=3 prec 0.94 rec 0.51 | gnc_ok  0/3 ate_med  23.62 dev_med  16.02 gnc_sec   5.4
 k=20 none       n=3 prec 0.66 rec 1.00 | gnc_ok  0/3 ate_med 121.03 dev_med 300.28 gnc_sec  22.0
