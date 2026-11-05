import numpy as np
import forward_kin as fk

poses = {"Pose 1": [0, 0, 0, 0],
         "Pose 2": [0, 55, -60, 0],
         "Pose 3": [0, -80, 70, 0]}

for name, pose in poses.items():
    p_true, _ = fk.forward_kin(np.radians(pose))

    # --- L4 + 5 cm ---
    fk.LAMBDA_3 = (fk.L_4 + 0.05) + fk.L_5
    p_err, _ = fk.forward_kin(np.radians(pose))
    print(name, "L4:", np.linalg.norm(p_err - p_true))

    # restore
    fk.LAMBDA_3 = fk.L_4 + fk.L_5