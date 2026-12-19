# Discrete route-indexed active perception

The state for the controller is `(i,k,a_prev,h_run,h_total,last_pose_available)`.
The geometric route index `i` and acquisition clock `t_k=0.1k` are
separate. The evaluator keeps the recorded T105 optical poses in a
first-camera gauge. The controller sees the executed progress index,
last estimation availability and simulated issue packet. It receives
no reference pose or future observation.

For admitted stride `a`, the next index is `min(120,i+a)`.
A positive stride produces exactly one observation at that destination
on tick `k+1`. Holding produces no geometric observation, consumes a
tick and leaves the next issue photometer available with the declared
new independent detector draw. Completion or the 150-tick deadline
terminates the mission. Geometric travel distances are obtained from
the recorded polyline for scoring only.

The scene and depth are drawn from the destination viewpoint. The
T87/T100 optical operator uses the atmospheric state from the
acquisition tick, on recorded slant paths. The same independently
generated coefficient history drives every policy in the paired block.
Motion on the route changes where and when RGB is observed. It never
changes the atmosphere's clock.

## Common utility

The reactive arm uses the measured posterior marginal at all horizons.
Persistence uses frozen advection. M08 additionally propagates the OU
transition. Both prospective arms start from the same nominal T90
measurement-conditioned bank. Their separate .1 and .6 s marginals
supply expected squared band-mean transmission at 10 m. This
ensemble average is a conditional image-quality proxy. It supplies
no geometric residual weight or measurement covariance.

The frozen score balances forward progress and mission completion,
short-horizon support based on the clean adjacent inlier curve,
a signed .6 s change term that can favor deferral during predicted
clearing, change cost and one elapsed tick of mission cost. The
short-horizon expected support term also responds to the latest
pose-availability flag. Slowing trades geometric overlap against
acquisition count and time. Holding is only a timing action. A
higher expected transmission alone is not an operational benefit.

The evaluation prioritizes completion and progress alongside time,
action changes and exact checkpoint support. The common first-pose
metric gauge preserves scale. Exact shared checkpoints and consecutive
shared checkpoint intervals support separate pose comparisons without
interpolation or unequal frame-density averaging.
