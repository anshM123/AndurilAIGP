"""
explore_simulator.py
Clean exploration of what's available for the Anduril simulator.
"""

import importlib
from importlib.metadata import distributions

print("=== Exploring Installed Packages ===\n")

# Search for packages that might be related to the simulator
keywords = ["drone", "anduril", "sim", "gp", "dcl", "neros", "control", "client", "air"]

found_packages = []

for dist in distributions():
    name = dist.metadata["Name"].lower() if dist.metadata["Name"] else ""
    if any(kw in name for kw in keywords):
        found_packages.append(dist.metadata["Name"])
        print(f"✅ Found: {dist.metadata['Name']} ({dist.version})")

if not found_packages:
    print("No packages with common keywords found.")
else:
    print(f"\nRelevant packages: {found_packages}")

print("\n=== Trying common import names ===")

possible_imports = [
    "simulator",
    "client",
    "gp_client",
    "anduril_client",
    "drone_sim",
    "competition",
    "air_sim",
    "dcl_client",
    "neros_client",
]

for name in possible_imports:
    try:
        mod = importlib.import_module(name)
        print(f"\n✅ Successfully imported: {name}")
        attrs = [x for x in dir(mod) if not x.startswith("_")]
        print(f"   Public names: {attrs[:20]}")
    except ImportError:
        pass

print("\n=== Done ===")
print("\nPlease copy and paste the full output.")