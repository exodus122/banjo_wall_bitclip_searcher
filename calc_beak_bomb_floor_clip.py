import numpy as np

# Final position (point the ray should go through)
P = np.array([-1797.5118408203125000, -50.0000000000000000, -4588.4033203125000000], dtype=np.float32)

# Movement per frame (direction)
d = np.array([-18.420951843262, -138.57382202148, 7.6134843826294], dtype=np.float32)

# Number of frames to reach the final position from the start
t = np.float32(1.0)  # positive, since we're computing back from the final

# Calculate the starting position
Start = P - t * d

# Also compute the end point (should equal P)
End = Start + t * d

# Print with full float32 precision
np.set_printoptions(precision=8, floatmode='fixed')

print("Start:", Start)
print("End:  ", End)
print("P:     ", P)  # Should match End