import numpy as np

# Movement per frame (direction)
d = np.array([0.2197265625, -11.9694213867, -139.487182617], dtype=np.float32)

# Point the ray should go through
P = np.array([6186.77734375, 732.7097778320312, 503.0], dtype=np.float32)

# Go "behind" the point by a small number of frames (e.g., -0.5 frames)
t = np.float32(-2.5)

# Starting point = P + t * d
Start = P + t * d

# Also compute the end point after +1 frame (just to confirm it's behind the point)
End = Start + 1.0 * d

print(Start, End)