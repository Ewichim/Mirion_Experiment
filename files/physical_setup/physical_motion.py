# %% [markdown]
# # Source motion above a concrete floor
# Run from the physical_setup directory. Each shielded case has a matching
# air reference with the same floor. Detector readings are field
# estimates at the modeled sensitive region. All distances are in cm.

# %%
from datetime import date, datetime
from pathlib import Path
from time import perf_counter
import json
import shutil
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Patch, Rectangle
import openmc


project = Path(__file__).resolve().parent if "__file__" in globals() else Path.cwd()
studies = ["cs137", "ambe", "ambe_two_rows"]
ambe_shield_rows = {"ambe": 3, "ambe_two_rows": 2}
ambe_row_width_cm = 10.0
positions = {"cs137": np.linspace(20, 0, 32), "ambe": np.arange(-10, 31)}
distances = {"cs137": np.linspace(0, 25, 9), "ambe": np.linspace(0, 60, 11)}
positions["ambe_two_rows"] = positions["ambe"]
distances["ambe_two_rows"] = distances["ambe"]
histories = {"cs137": 5_200_000, "ambe": 1_400_000, "ambe_two_rows": 1_400_000}
batches = 40
threads = 8
minimum_edge_gap_cm = 1.0
base_z = 10.
# Bounding dimensions of RDS-32.stl, in its supplied upright orientation.
cs_detector_size_cm = np.array([3.30, 7.34, 11.81])
ambe_detector_radius_cm = 10.0
cs_reference_date = date(2018, 7, 1)  # Midyear estimate until the certificate date is available.
experiment_date = date(2026, 12, 17)
cs_reference_uci = 9.85
cs_half_life_years = 30.018
cs_gamma_yield = 0.8501
ambe_activity_mci = 10.0
ambe_distance_cm = 30.0
# Typical AmBe emission rate per curie; replace with the source certificate value.
ambe_yield_n_s_per_ci = 2.2e6
output = project / "outputs" / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
output.mkdir(parents=True)
print(f"Run folder: {output}", flush=True)
spectrum = pd.read_csv(project.parent / "ambe/data/ambe_iso8529_2021.csv")
edges = np.r_[spectrum.energy_low_MeV, spectrum.energy_high_MeV.iloc[-1]] * 1e6
neutron_energy = openmc.stats.Tabular(edges, np.r_[spectrum.small_group_probability / np.diff(edges), 0], interpolation="histogram")

# %% [markdown]
# The stands and detector housings are represented by air. The Cs-137 tally
# is the upright rectangular envelope of the supplied RDS-32 mesh
# (3.30 × 7.34 × 11.81 cm). The AmBe rem-ball tally is a 20 cm air sphere.
# These volumes give spatially averaged ambient dose equivalent estimates.
# At zero displacement the aligned source is 1 cm from the RDS front face
# or the nearest tangent point on the rem-ball. Displacement translates
# the detector along x. The concrete floor extends 2 m either side of the
# origin. Contiguous bricks of one material
# form a single rectangular shield. The AmBe rows run side by side along y.
# Both stacks start at y = −10 cm. Removing the positive-y row moves the
# edge from +20 to +10 cm. Both scans use the same air-reference tallies.
#
# Cs-137 uses the 661.657 keV line in equilibrium with Ba-137m and the
# [DDEP decay evaluation](https://www.sciencedirect.com/science/article/pii/S0969804324000198).
# For AmBe the provisional emission rate uses the
# [manufacturer's nominal yield](https://www.qsa-global.com/industrial-ambe-neutron-sources).
# The spectrum-averaged ICRP 74 coefficient gives a free-air point-source
# dose-rate check at 30 cm.

# %%
age_years = (experiment_date - cs_reference_date).days / 365.2425
cs_activity_bq = cs_reference_uci * 3.7e4 * 2**(-age_years / cs_half_life_years)
energy_ev, neutron_coeff = openmc.data.dose_coefficients(
    "neutron", data_source="icrp74", dose_quantity="ambient")
# Integrate the linearly interpolated coefficient over each uniform energy bin.
group_coeff = []
for low, high in zip(edges[:-1], edges[1:]):
    grid = np.r_[low, energy_ev[(low < energy_ev) & (energy_ev < high)], high]
    group_coeff.append(np.trapezoid(np.interp(grid, energy_ev, neutron_coeff), grid) / (high-low))
mean_coeff_psv_cm2 = np.average(group_coeff, weights=spectrum.small_group_probability)
ambe_rate = ambe_activity_mci * 1e-3 * ambe_yield_n_s_per_ci
ambe_usv_h = ambe_rate * mean_coeff_psv_cm2 * 0.0036 / (4*np.pi*ambe_distance_cm**2)
source_rate = {"cs137": cs_activity_bq * cs_gamma_yield, "ambe": ambe_rate, "ambe_two_rows": ambe_rate}
print(f"Cs-137: {cs_activity_bq:.4g} Bq, {source_rate['cs137']:.4g} photons/s")
print(f"AmBe: {mean_coeff_psv_cm2:.2f} pSv cm², {ambe_rate:.4g} neutrons/s")
print(f"AmBe free-air estimate at {ambe_distance_cm:g} cm: {ambe_usv_h/10:.3g} mrem/h")

def box(x0, x1, y0, y1, z0, z1):
    return (+openmc.XPlane(x0=x0) & -openmc.XPlane(x0=x1)
            & +openmc.YPlane(y0=y0) & -openmc.YPlane(y0=y1)
            & +openmc.ZPlane(z0=z0) & -openmc.ZPlane(z0=z1))

def material(name, density, fractions):
    mat = openmc.Material(name=name)
    mat.set_density("g/cm3", density)
    for element, fraction in fractions.items():
        mat.add_element(element, fraction, percent_type="wo")
    return mat

air = material("Air", .001205, {"N": .755, "O": .232, "Ar": .013})
lead = material("Lead", 11.35, {"Pb": 1})
tile = material("RecoRad", .945, {"H": .1206, "B": .02, "C": .8493, "O": .0046,
                                   "Al": .0015, "Si": .002, "Fe": .002})
tile.add_s_alpha_beta("c_H_in_CH2")
concrete = material("Ordinary concrete", 2.3, {"H": .0221, "C": .002484, "O": .574930,
    "Na": .015208, "Mg": .001266, "Al": .019953, "Si": .304627, "K": .010045,
    "Ca": .042951, "Fe": .006435})
concrete.add_s_alpha_beta("c_H_in_H2O")
# %%
def build_case(study, y, distance, shielded, seed):
    cs = study == "cs137"
    sz = base_z + (6.2 if cs else 13.15)
    if cs:
        dy, dz = 0, base_z+7.5
        half_x, half_y, half_z = cs_detector_size_cm/2
        # At aligned y and the source height, the front face is 1 cm away.
        detector_x = -2 + minimum_edge_gap_cm + half_x + distance
        scoring_region = box(detector_x-half_x, detector_x+half_x,
                             dy-half_y, dy+half_y, dz-half_z, dz+half_z)
        volume_cm3 = float(np.prod(cs_detector_size_cm))
        bias_radius = float(np.linalg.norm(cs_detector_size_cm/2))
    else:
        dy, dz = 30, base_z+12
        radius = ambe_detector_radius_cm
        # The closest 3D distance to the rem-ball surface is 1 cm at aligned y.
        closest_dx = np.sqrt((radius + minimum_edge_gap_cm)**2 - (dz - sz)**2)
        detector_x = -2 + closest_dx + distance
        scoring_region = -openmc.Sphere(x0=detector_x, y0=dy, z0=dz, r=radius)
        volume_cm3 = 4*np.pi*radius**3/3
        bias_radius = radius
    scoring = openmc.Cell(name="Air scoring volume", fill=air, region=scoring_region)
    cells = [scoring, openmc.Cell(name="Concrete floor", fill=concrete,
                                  region=box(-200,200,-200,200,-30,0))]
    if shielded:
        shield_region = (box(0, 5, 5, 25, base_z, base_z+20) if cs else
                         box(0, 20, -10, -10 + ambe_shield_rows[study]*ambe_row_width_cm, base_z, base_z+20))
        cells.append(openmc.Cell(name="Shield", fill=lead if cs else tile, region=shield_region))
    outside = -openmc.Sphere(r=400, boundary_type="vacuum")
    for cell in cells:
        outside &= ~cell.region
    cells.append(openmc.Cell(fill=air, region=outside))
    source = openmc.IndependentSource(space=openmc.stats.Point((-2,y,sz)),
        energy=openmc.stats.Discrete([661657],[1]) if cs else neutron_energy,
        particle="photon" if cs else "neutron")
    # Bias isotropic emission toward the detector with OpenMC source weights.
    direction = np.array([detector_x+2, dy-y, dz-sz])
    length = np.linalg.norm(direction)
    # For the box, use a cone enclosing its bounding sphere. At close range
    # the source may be inside that bounding sphere, so sample isotropically.
    if length > bias_radius:
        cone = np.sqrt(1-(bias_radius/length)**2)
        split = cone/2 if cone <= .5 else .5
        bias = openmc.stats.Tabular([-1, split, cone, 1],
            [.15/(1+split), .50/(cone-split), .35/(1-cone), 0], interpolation="histogram")
        source.angle = openmc.stats.PolarAzimuthal(mu=openmc.stats.Uniform(-1,1,bias=bias),
            reference_uvw=direction/length)
    settings = openmc.Settings()
    settings.run_mode = "fixed source"
    settings.source = source
    settings.photon_transport = cs
    settings.seed = seed
    settings.batches = batches
    settings.particles = histories[study] // batches
    settings.output = {"summary":False,"tallies":False}
    particle = "photon" if cs else "neutron"
    energy, coeff = openmc.data.dose_coefficients(particle, data_source="icrp74", dose_quantity="ambient")
    if particle == "neutron":
        energy, coeff = np.r_[0,energy], np.r_[coeff[0],coeff]
    tally = openmc.Tally(name=particle)
    tally.filters = [openmc.CellFilter(scoring), openmc.ParticleFilter([particle]),
                     openmc.EnergyFunctionFilter(energy,coeff)]
    tally.scores = ["flux"]
    model = openmc.Model(geometry=openmc.Geometry(cells), settings=settings, tallies=openmc.Tallies([tally]))
    return model, detector_x, volume_cm3


def plot_setup(study, model, directory):
    """Orthographic projections and a 3D view of the simplified assembly."""
    cells = {cell.name: cell for cell in model.geometry.get_all_cells().values()}
    shield_low, shield_high = cells["Shield"].bounding_box
    detector_low, detector_high = cells["Air scoring volume"].bounding_box
    detector_center = (detector_low + detector_high)/2
    source = np.array(model.settings.source[0].space.xyz)
    source_path = np.array([[source[0], positions[study][0], source[2]],
                            [source[0], positions[study][-1], source[2]]])
    cs = study == "cs137"
    title = {"cs137": "Cs-137", "ambe": "AmBe · three rows",
             "ambe_two_rows": "AmBe · two rows"}[study]
    shield_color = "#c5ac7d"
    detector_color = "#53a8c0"
    source_color = "#a22e49"
    shield_label = cells["Shield"].fill.name
    detector_label = "RDS air box" if cs else "Rem-ball air sphere"
    low = np.minimum.reduce([shield_low, detector_low, source_path.min(axis=0)])
    high = np.maximum.reduce([shield_high, detector_high, source_path.max(axis=0)])
    low -= 3
    high += 3
    low[2] = -4
    axes_names = ["x", "y", "z"]
    directory.mkdir(parents=True, exist_ok=True)
    for first, second in [(0, 1), (0, 2), (1, 2)]:
        basis = axes_names[first] + axes_names[second]
        fig, ax = plt.subplots(figsize=(7, 6), layout="constrained")
        if second == 2:
            ax.axhspan(low[2], 0, color="#dadada", label="Concrete floor")
        ax.add_patch(Rectangle((shield_low[first], shield_low[second]),
                     shield_high[first]-shield_low[first], shield_high[second]-shield_low[second],
                     facecolor=shield_color, edgecolor="#786040", alpha=.85, label=shield_label))
        if cs:
            detector_patch = Rectangle((detector_low[first], detector_low[second]),
                detector_high[first]-detector_low[first], detector_high[second]-detector_low[second])
        else:
            detector_patch = Circle((detector_center[first], detector_center[second]),
                                    ambe_detector_radius_cm)
        detector_patch.set(facecolor=detector_color, edgecolor="#21596b", alpha=.7, label=detector_label)
        ax.add_patch(detector_patch)
        ax.plot(source_path[:, first], source_path[:, second], "--", color=source_color, label="Source travel")
        ax.scatter(source[first], source[second], marker="*", s=110, color=source_color,
                   zorder=5, label="Aligned point source")
        ax.set(xlim=(low[first], high[first]), ylim=(low[second], high[second]), aspect="equal",
               xlabel=f"{axes_names[first]} (cm)", ylabel=f"{axes_names[second]} (cm)",
               title=f"{title} · {basis.upper()} projection\nDetector at zero displacement")
        ax.grid(alpha=.15)
        ax.legend(loc="upper left", bbox_to_anchor=(1.01, 1), fontsize=8)
        fig.savefig(directory/f"setup_{basis}.png", dpi=180)
        plt.close(fig)

    fig = plt.figure(figsize=(8, 7), layout="constrained")
    ax = fig.add_subplot(projection="3d", computed_zorder=False)
    ax.bar3d(*shield_low, *(shield_high-shield_low), color=shield_color, alpha=.6, zorder=2)
    if cs:
        ax.bar3d(*detector_low, *(detector_high-detector_low), color=detector_color, alpha=.65, zorder=3)
    else:
        longitude, latitude = np.meshgrid(np.linspace(0, 2*np.pi, 48), np.linspace(0, np.pi, 24))
        ax.plot_surface(detector_center[0]+ambe_detector_radius_cm*np.cos(longitude)*np.sin(latitude),
                        detector_center[1]+ambe_detector_radius_cm*np.sin(longitude)*np.sin(latitude),
                        detector_center[2]+ambe_detector_radius_cm*np.cos(latitude),
                        color=detector_color, alpha=.65, zorder=3)
    xx, yy = np.meshgrid([low[0], high[0]], [low[1], high[1]])
    ax.plot_surface(xx, yy, np.zeros_like(xx), color="#dadada", alpha=.5, zorder=1)
    ax.plot(*source_path.T, "--", color=source_color, linewidth=2, zorder=5)
    ax.scatter(*source, marker="*", s=130, color=source_color, depthshade=False, zorder=6)
    ax.set(xlim=(low[0], high[0]), ylim=(low[1], high[1]), zlim=(low[2], high[2]),
           xlabel="x (cm)", ylabel="y (cm)", zlabel="z (cm)",
           title=f"{title} · 3D geometry at zero detector displacement")
    ax.set_box_aspect(high-low)
    ax.view_init(elev=25, azim=-125)
    ax.legend(handles=[Patch(facecolor=shield_color, label=shield_label),
                      Patch(facecolor=detector_color, label=detector_label),
                      Patch(facecolor=source_color, label="Source and travel"),
                      Patch(facecolor="#dadada", label="Floor top at z = 0")],
              loc="upper left", fontsize=8)
    fig.savefig(directory/"setup_3d.png", dpi=180, bbox_inches="tight", pad_inches=.2)
    plt.close(fig)

# %% [markdown]
# ## Setup views and run parameters
# The projections show the shield, source travel and tally at the closest
# detector position, and the 3D view shows their relative locations.
# The paired cases use independent seeds. Source rates convert the integrated
# fluence-weighted tally to ambient dose equivalent rate in µSv/h.

# %%
total_cases = sum(len(positions[study]) * len(distances[study]) *
                  (1 if study == "ambe_two_rows" else 2) for study in studies)
print(f"{total_cases} transport cases on {threads} threads")
shutil.copy2(project/"physical_motion.py", output/"physical_motion.py")
shutil.copy2(project.parent/"ambe/data/ambe_iso8529_2021.csv", output/"ambe_iso8529_2021.csv")
(output/"run_metadata.json").write_text(json.dumps(dict(histories=histories, batches=batches, total_cases=total_cases,
    ambe_shield_rows=ambe_shield_rows, ambe_row_width_cm=ambe_row_width_cm,
    minimum_edge_gap_cm=minimum_edge_gap_cm, cs_detector_size_cm=cs_detector_size_cm.tolist(),
    ambe_detector_radius_cm=ambe_detector_radius_cm, threads=threads, cs_reference_date=str(cs_reference_date), experiment_date=str(experiment_date),
    cs_reference_uci=cs_reference_uci, cs_activity_bq=cs_activity_bq, cs_half_life_years=cs_half_life_years, cs_gamma_yield=cs_gamma_yield,
    ambe_mci=ambe_activity_mci, ambe_reference_cm=ambe_distance_cm,
    ambe_yield_n_s_per_ci=ambe_yield_n_s_per_ci, ambe_free_air_usv_h=ambe_usv_h,
    neutron_mean_psv_cm2=mean_coeff_psv_cm2, base_z_cm=base_z, source_rates=source_rate,
    source_y_cm={k:v.tolist() for k,v in positions.items()},
    detector_displacements_cm={k:v.tolist() for k,v in distances.items()}), indent=2))
for study in studies:
    aligned_y = 0.0 if study == "cs137" else 30.0
    preview_model, _, _ = build_case(study, aligned_y, 0.0, True, 67001)
    plot_setup(study, preview_model, output/study)

# %% [markdown]
# ## Transport
# The two AmBe scans share the same air reference at each coordinate.
# The elapsed time includes cross-section loading and transport.

# %%
start_time = perf_counter()
completed = 0
for study in studies:
    directory = output / study
    conditions = (True,) if study == "ambe_two_rows" else (True, False)
    for distance in distances[study]:
        for y in positions[study]:
            for shielded in conditions:
                seed = 67001 + completed
                model, dx, volume_cm3 = build_case(study,float(y),float(distance),shielded,seed)
                name = f"{study}_dx{distance:g}_y{y:.4f}_" + ("shield" if shielded else "air")
                case = output / "cases" / name
                case.mkdir(parents=True)
                path = model.run(cwd=case,threads=threads,output=False)
                row = dict(study=study,case=name,shielded=shielded,source_y_cm=y,
                           shield_rows=ambe_shield_rows.get(study) if shielded else 0,
                           distance_cm=distance,detector_x_cm=dx,detector_volume_cm3=volume_cm3,seed=seed,
                           histories=model.settings.particles*batches)
                particle = "photon" if study == "cs137" else "neutron"
                with openmc.StatePoint(path) as sp:
                    tally = sp.get_tally(name=particle)
                    factor = source_rate[study] * .0036 / volume_cm3
                    row[particle+"_usv_h"] = tally.mean.item() * factor
                    row[particle+"_std"] = tally.std_dev.item() * factor
                table = directory / "cases.csv"
                pd.DataFrame([row]).to_csv(table, mode="a", header=not table.exists(), index=False)
                completed += 1
                elapsed_hours = (perf_counter() - start_time) / 3600
                progress = f"{completed}/{total_cases}  {elapsed_hours:.2f} h  {name}"
                print(progress, flush=True)
                with (output / "transport.log").open("a") as log:
                    print(progress, file=log)

# %% [markdown]
# ## Dose profiles
# Percentage remaining uses the air reference at the same coordinates.
# The shaded interval uses linear interpolation between adjacent mean values
# that bracket 1% and 99% remaining along the direction of source travel.

# %%
for study in studies:
    directory = output / study
    data = pd.read_csv(directory/"cases.csv")
    if study == "ambe_two_rows":
        reference = pd.read_csv(output/"ambe"/"cases.csv")
        data = pd.concat([data, reference[~reference.shielded]], ignore_index=True)
    particle = "photon" if study == "cs137" else "neutron"
    for distance, group in data.groupby("distance_cm"):
        a = group[group.shielded].set_index("source_y_cm")
        b = group[~group.shielded].set_index("source_y_cm").loc[a.index]
        dose, error = a[particle+"_usv_h"], a[particle+"_std"]
        ref = b[particle+"_usv_h"].replace(0,np.nan)
        pct = 100*dose/ref
        err = 100*np.hypot(error/ref,dose*b[particle+"_std"]/ref**2)
        for label,values,errors,unit in [("dose",dose,error,"µSv/h"),("remaining",pct,err,"%"),("reduction",100-pct,err,"%")]:
            fig,ax = plt.subplots()
            ax.errorbar(a.index,values,yerr=errors,fmt=".-")
            crossings=[]
            for level in (1,99):
                for i in range(len(pct)-1):
                    p,q=pct.iloc[i:i+2]
                    if p<=level<=q and p<q:
                        crossings.append(a.index[i]+(a.index[i+1]-a.index[i])*(level-p)/(q-p))
                        break
            if len(crossings)==2:
                ax.axvspan(*sorted(crossings),alpha=.12)
            ax.set(xlabel="Source y (cm)",ylabel=f"H*(10) {label} ({unit})",
                   title=f"{study} · {particle} · detector displacement {distance:g} cm")
            fig.savefig(directory/f"{particle}_{label}_d{distance:g}.png",bbox_inches="tight")
            plt.close(fig)
    data.to_csv(directory/"results.csv",index=False)
print(f"Analysis complete. Results saved in {output}")
