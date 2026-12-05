# A single cargo delivery request.
string id                 # unique request id, e.g. "REQ-001"
float32 weight_kg         # cargo weight
string pickup_location    # location id from locations.yaml (e.g. "distribution_center")
string dropoff_location   # location id from locations.yaml (e.g. "library")
uint8 priority            # 1 = low ... 5 = urgent
builtin_interfaces/Time created_at
