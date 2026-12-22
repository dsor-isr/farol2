# CPF theory and gain tuning

This page describes the cooperative path-following controller used by
`farol2_cpf`: its coordination variable, neighbor prediction, synchronization
law and event-triggered communication. For configuration, mission workflow and
ROS interfaces, see the [package README](../README.md).

## Path parameter and scope

Vehicle i follows a path $p_i(\gamma_i)$. Its path follower receives nominal
parameter speed $v_{d,i}$ from planning and CPF correction $v_{c,i}$. The
combination $v_{d,i}+v_{c,i}$ is a desired gamma speed; the actual gamma evolution
also depends on the selected PF algorithm, tracking errors and limits.

CPF aims to synchronize corresponding progress, $\gamma_i\approx\gamma_j$.
The paths must therefore have compatible gamma origins, scales and section
ordering. Equal gamma on two independently chosen paths does not necessarily
mean equal distance traveled or a useful formation. CPF does not generate path
offsets, measure inter-vehicle separation, or perform collision avoidance.

For a path derivative $p'_i(\gamma_i)$, the signed tangential-speed contribution
associated with the correction is:

$$
\Delta U_i = \|p'_i(\gamma_i)\|\,v_{c,i}.
$$

This is the path-to-speed conversion before PF limits, not a guarantee of actual
vehicle speed. A 100 m line parameterized from 0 to 1 has derivative norm 100 m:
0.001 gamma/s corresponds to 0.1 m/s, while 0.01 gamma/s corresponds to 1 m/s.

## Neighbor prediction

Let $t^r_j$ be the local receipt time of the most recent active sample from
vehicle j, containing $\gamma_j$ and nominal speed $v_{d,j}$. The receiver predicts:

$$
\hat\gamma_j(t)=\gamma_j+v_{d,j}(t-t^r_j).
$$

The advertised speed is the nominal speed, without CPF correction or PF tracking
terms. Differences between actual and predicted progress are handled through
later updates. Prediction is a constant-speed approximation between samples.

Time is taken from the receiver's node clock. Sender timestamps do not enter this
equation, so there is no network-delay compensation. Only fresh active samples
contribute; an inactive announcement removes the sender immediately, and silence
eventually removes it through `peer_timeout`.

## Synchronization law and signs

Let $A$ be the binary adjacency matrix, with $A_{ij}=1$ when vehicle i uses
vehicle j. At time t, define $\mathcal N_i(t)$ as those selected neighbors with
usable, fresh samples. For a nonempty neighbor set:

$$
\bar\gamma_i(t)=\frac{1}{|\mathcal N_i(t)|}
  \sum_{j\in\mathcal N_i(t)}\hat\gamma_j(t),
\qquad
e_i(t)=\gamma_i(t)-\bar\gamma_i(t),
$$

$$
v_{c,i}(t)=-k_\epsilon\tanh(e_i(t)).
$$

A positive error means the local vehicle is ahead and receives a negative
correction. A negative error produces a positive correction. The correction
magnitude is bounded by $k_\epsilon$, with $v_{c,i}\approx-k_\epsilon e_i$ for small
errors in the configured gamma scale. Increasing `k_epsilon` increases both the
small-error response and the maximum correction; there is no separate error-scale
gain inside the tanh.

The mean uses the number of currently usable neighbors, not the configured
network size. Without fresh local data or any usable neighbors, $v_{c,i}=0$.
Removing a neighbor or changing topology can change the mean and correction
immediately. A disconnected topology cannot coordinate all of its components;
the implementation validates matrix shape and values, not graph connectivity or
closed-loop convergence.

## Event-triggered communication

Each vehicle tracks its last broadcast gamma $\gamma^b_i$, nominal speed
$v^b_{d,i}$, and broadcast time $t^b_i$. Its estimate of the progress advertised
to peers is:

$$
\hat\gamma^b_i(t)=\gamma^b_i+v^b_{d,i}(t-t^b_i).
$$

Let $t^0_i$ be the first broadcast time since the last reset. The error threshold
is:

$$
h_i(t)=c_0+c_1\exp[-\alpha(t-t^0_i)].
$$

An event occurs when:

$$
|\hat\gamma^b_i(t)-\gamma_i(t)|>h_i(t).
$$

With fresh local data, the first broadcast is unconditional. A nominal-speed
change also causes a broadcast, as does reaching `max_broadcast_interval` since
the previous broadcast. These conditions are evaluated at `node_frequency`.
The maximum interval therefore has up to one timer period of scheduling delay,
before allowing for network and executor delays.

`c0` is the long-term threshold, `c1` its initial extra allowance, and `alpha` the
decay rate. Increasing either threshold allows more prediction error before
sending. Increasing `alpha` makes the initial allowance disappear faster. With
`alpha=0`, the threshold stays at `c0+c1`; with `c1=0`, it stays at `c0`.

Periodic refresh bounds silence even when the predictor is accurate. It gives
new or recovering participants a current sample and allows peer expiry to be
configured independently of event frequency. It does not mean every participant
is ready or that a peer's PF is progressing correctly.

## Gain selection

1. Establish matching path parameterizations and nominal gamma rates. Use paths
   and speeds that the individual PF/inner-loop controllers can track before
   introducing cooperation.
2. Choose a tolerable physical speed adjustment and convert it to gamma/s using
   the path derivative. For a 100 m line, a bound of 0.2 m/s corresponds to
   `k_epsilon=0.002`. The supplied example's `0.01` permits up to 1 m/s on that
   same line; it is not a universal vehicle gain.
3. Choose `c0` from acceptable progress-prediction error. On that line,
   `c0=0.001` represents 0.1 m along the path. Set `c1` and `alpha` for the extra
   error permitted during the initial transient. Raising the threshold reduces
   event traffic but permits larger prediction errors.
4. Select `node_frequency`, maximum broadcast interval and peer timeout together.
   The peer timeout must exceed the refresh interval plus one timer period;
   allow additional margin for actual communication and scheduling delays.
5. Observe gamma agreement, `vc`, broadcast intervals and PF tracking while
   adjusting gains. Check startup differences, topology changes and peer loss,
   as well as steady operation.

All gains are finite and nonnegative. Setting `k_epsilon=0` disables the speed
correction while communication continues. CPF does not ensure that
$v_{d,i}+v_{c,i}$ remains nonnegative; consider nominal speed, path scaling and
the PF controller's limits when selecting the correction bound.

Live tuning preserves prediction samples and broadcast history. In particular,
changing `c1` or `alpha` uses elapsed time from the original first broadcast,
rather than starting a new transient. Accepted gains take effect on the next
tick without a ramp. See [runtime gain tuning](operation.md#runtime-tuning)
for the parameter commands and atomic-update behavior.
