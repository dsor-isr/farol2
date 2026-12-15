# Select a controller

Each selection endpoint is `/<vehicle>/path_following/Set<Controller>` using
`std_srvs/srv/Trigger`. Names are `SetBreivik`, `SetFossen`, `SetPramod`, `SetRavi`,
`SetIlos`, `SetLapierre`, `SetSamson`, `SetAguiar`, `SetMarcelo`, `SetRomulo` and
`SetRelativeHeading`. See [controller choices](controllers.md).

Selection is rejected while running. When stopped, selection discards the old
controller and constructs the new one using its named ROS parameters. This also
discards runtime-only gain changes and controller memory. Missing/invalid
construction parameters return `success=false`; the previous controller is
already gone, so select a valid one before Start. Selection does not start motion.

The startup `default_algorithm` accepts the lowercase keys in the README,
case-insensitively. Startup failure attempts `breivik` as fallback; its gains
must still be present. YAML key order has no effect on construction.
