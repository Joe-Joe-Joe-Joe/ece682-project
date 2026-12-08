run_sim.m runs the simulation
- set run duration with tend
- set the wind disturbance with generate_wind(t)

visualize.m plots the results
- not all the plots in visualize are applicable to all controllers, ive done my best to automate the process

to switch which controller is being used, run the associated script
- h2.m (H2 optimal)
- gen_tracking_ctl_obs (output tracking controller)
- gen_ctl_obs (basic observer based feedback; also does LQR)


