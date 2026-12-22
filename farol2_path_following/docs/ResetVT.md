# Reset virtual target

`/<vehicle>/path_following/ResetVT` uses
[`farol2_path_following/srv/ResetVT`](../srv/ResetVT.srv). Request `value` is a
float64 gamma (default constant 0); response is `success`.

Breivik, Lapierre, Aguiar, Marcelo, Romulo and RelativeHeading set their internal
gamma and clear its derivative state. The value is not checked against path
bounds. The service does not reset planning or immediately publish a new target;
the next controller publication carries it. It can be called while running.

Closest-point controllers inherit a successful no-op. Therefore `success=true`
does not mean planning's nearest point changed. With no allocated controller the
request fails. See [progress modes](controllers.md#progress-and-compatibility).
