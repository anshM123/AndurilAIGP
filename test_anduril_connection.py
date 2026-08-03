"""
test_anduril_connection.py
Simple script to explore what's available in the Anduril simulator.
"""

print("=== Testing Anduril Simulator Connection ===\n")

# Try common possible package names
possible_imports = [
    "dcl",
    "anduril",
    "neros",
    "drone_control",
    "anduril_sdk",
]

found_package = None

for name in possible_imports:
    try:
        module = __import__(name)
        print(f"✅ Successfully imported: {name}")
        print(f"   Module: {module}")
        found_package = name
        break
    except ImportError:
        print(f"❌ Could not import: {name}")

if not found_package:
    print("\n⚠️  No common package found. The SDK might have a different name.")
    print("Please check how you normally start the simulator or what package was provided to you.")
else:
    print(f"\n✅ Found package: {found_package}")
    print("\nTrying to explore what's inside...")

    try:
        # Try to find common classes
        if hasattr(module, '__all__'):
            print(f"\nExposed names (__all__): {module.__all__}")

        # List top-level attributes
        attrs = [attr for attr in dir(module) if not attr.startswith("_")]
        print(f"\nTop-level attributes/classes in {found_package}:")
        for attr in attrs[:30]:  # Limit output
            print(f"  - {attr}")

        print("\n(Showing first 30 items only)")

    except Exception as e:
        print(f"Error while exploring: {e}")

print("\n=== Test finished ===")