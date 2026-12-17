# N1 Simple 1

Only a fresh continuous N1 Home episode is eligible. The gate stays open.
Use three on-board cameras, head depth, robot encoders, fingertip pressures,
command history, fixture drawings and snap receipts. No object state, scores,
imported actions or intermediate scene resets. Unlimited simulation time.
Home and audit start with identical MJCF and only actuator controls are replayed.

* Opposed robot contact on the scraper handle, followed by actual blade force
  above 0.03 N on the print while gripping and at least 20 mm outward travel.
  The entire print must pass outside the printer (x below 710 mm including tab).
* The print must then be picked and lifted at least 15 mm, seated on the
  driven F2 joint, followed by three picked modules seated on the palm.
  The drive and shoe arrive as one part. The printed link carries its pad.
* Snaps require contact above 0.03 N at the mating faces, error at most
  2 mm and 3 degrees over 40 consecutive ms, drift below 0.5 mm and
  1 degree across that dwell. Lock the measured transform without pose edits.
  Never lock flex or yaw. Recheck alignment during functional tests.
* At least one snap also requires continuous simultaneous opposed grasps
  on different free assemblies through seating. Each hand needs thumb and
  finger bank above 0.12 N each, for at least 250 ms, during at least 8 mm
  axial insertion with initial lateral offset below 6 mm. Support drift no
  more than 3 mm or 3 degrees. No fixed fixture may attach to either body.
  Log intervals, body identities, minimum forces, drift, stroke and fit.
* With arms clear, 2 s stable rest. Then 30 g block above 823 mm, >0.1 N
  each from product F1, F2 pad and thumb, no other support or robot contact
  for 2000 consecutive ms. Release to bench below 810 mm with >0.05 N
  bench reaction, all flex below -0.05 and no product or robot contact.
  No credit inherited from prior editions.

The auditor uses a conservative 125 mm bound from the link origin to
verify clearance. During rest and load both TCPs must be over 190 mm
from the palm with zero robot contact above numerical tolerance. Report
the longest continuous load interval. Require at least the final 200 ms
on the bench. Presentation and retrieval use the robot outside the
independent hold interval, as in the original N1 release test.
