# Single person detection in normalized / pixel coordinates with optional
# lightweight torso HSV appearance descriptor for multi-person re-association.
float32 x_min        # bounding box left (pixels)
float32 y_min        # bounding box top (pixels)
float32 x_max        # bounding box right (pixels)
float32 y_max        # bounding box bottom (pixels)
float32 score        # detector confidence [0, 1]
float32[] appearance # L1-normalized torso HSV histogram (optional, e.g. 16 bins)
