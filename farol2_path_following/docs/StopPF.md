# Stop path following

`/<vehicle>/path_following/Stop` uses `std_srvs/srv/Trigger`. See the
[README](../README.md) and [Start](StartPF.md).

If running, the service publishes mission status 0 and returns `success=true`.
The node's mission-status callback then cancels the timer, resets controller
state and CPF correction, clears first-message flags and asynchronously calls
planning `ResetPath`. Any received mission status other than 6 does the same.
A call while already stopped succeeds without requesting another reset.

**Stopping clears the planning path; it is not pause/resume.** Load a new path
before restarting. The service does not wait for planning's response and sends
no final zero motion command; inner-loop reference expiry releases old commands.
It does not restore the former 3D velocity mode or disable depth/altitude control.
