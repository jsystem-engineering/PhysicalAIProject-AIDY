import sys
import json

if len(sys.argv) < 2:
    print("No JSON received")
    sys.exit(1)

command = json.loads(sys.argv[1])

print("===== Robot Server =====")
print(command)
print("========================")
