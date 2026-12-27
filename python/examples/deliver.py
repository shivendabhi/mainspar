"""Compares four aircraft that carry 2 kg over 100 km in an hour, and writes a report."""

from mainspar import Avionics, Concept, Mission, Study, Style

study = Study(
    mission=Mission(
        payload_mass=2.0,
        payload_size=(0.3, 0.12, 0.12),
        distance=100e3,
        time_limit=3600.0,
        headwind=5.0,
        stall_speed=12.0,
        climb_rate=2.0,
        climb_height=120.0,
        battery_reserve=0.2,
    ),
    concepts=[
        Concept("Plain wing, one motor", flaps=False, motors=1),
        Concept("Plain wing, two motors", flaps=False, motors=2),
        Concept("Flaps, one motor", flaps=True, motors=1),
        Concept("Flaps, two motors", flaps=True, motors=2),
    ],
    style=Style(wing="shell", tail="shell", body="shell", landing_gear=False),
    avionics=Avionics(mass=0.35, power=10.0, flap_mass=0.08),
    battery_voltage=25.2,
)

result = study.solve()
for contender in result.ranked:
    mass = contender.mass
    print(f"{contender.name:24} {mass.value:5.2f} kg, {mass.low:.2f} to {mass.high:.2f}")
for failure in result.failed:
    print(f"{failure.name:24} does not fly the mission")
print("Winner:", result.winner or "none. The report says why")
print("Report:", result.report("report.html").resolve())
