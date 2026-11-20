English | [简体中文](VALIDATION-ZH.md)

# Validation and deployment scope

v1.1.0 is the formal release assembled from the maintainer's 1108 operational copy. This document describes the software checks and the limits of what those checks can establish. It does not claim certified safety performance.

Before enabling motion at a site, review the local robot address, workspace, tool setup, controller and headset versions, axis directions, physical emergency stop, and stopping response. Published templates deliberately keep site confirmations disabled and use placeholder network and camera settings.

Offline verification uses simulated inputs and software boundaries. It cannot prove physical stopping distance, collision avoidance, a safe workspace, camera timing calibration, or successful communication with the installed hardware. Verify those items independently at the deployment site.

The former preview release included wrist-recovery and haptics work that is not part of v1.1.0. The original preview tag is retained for historical reference.
