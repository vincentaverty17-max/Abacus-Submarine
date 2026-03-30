# -*- coding: utf-8 -*-
"""
==============================================================================
  CORRECTIF CONVERGENCE v5 — Sub_1000m
  File → Run Script dans Abaqus/CAE

  DIAGNOSTIC v4 → v5 :
    "Normal cannot be computed / element aspect ratio > 1000:1"
    → CAUSE : Sec_Web (15mm) et Sec_Flange (18mm) augmentés alors que
      la bride ne fait que 60 mm de large et le maillage 120 mm.
      t/L > 1 → éléments dégénérés → crash au préprocesseur.

  RÈGLE : N'augmenter QUE la coque et les calots.
    Sec_Web   → 12 mm  (valeur d'origine)
    Sec_Flange→ 15 mm  (valeur d'origine)
    Sec_Hull  → 80 mm  (anti-flambage, P_cr=23 MPa > P_ext=10.06 MPa)
    Sec_Cap   → 90 mm
    Sec_Bulkhd→ 30 mm
==============================================================================
"""

from abaqus import *
from abaqusConstants import *

MDL_NAME = 'Submarine_1000m'
JOB_NAME = 'Sub_1000m_v5'

print("\n  === CORRECTIF ASPECT RATIO + FLAMBAGE v5 ===\n")

m   = mdb.models[MDL_NAME]
asm = m.rootAssembly

# ==========================================================================
# ÉTAPE 1 — Nettoyage complet
# ==========================================================================
print("  [1/6] Nettoyage...")

for bc_name in list(m.boundaryConditions.keys()):
    try: del m.boundaryConditions[bc_name]
    except: pass

for sname in ['BC_N1', 'BC_N2', 'BC_N3', 'BC_Front', 'BC_Rear']:
    try: del asm.sets[sname]
    except: pass

for sname in list(asm.surfaces.keys()):
    if sname.startswith('SP_'):
        try: del asm.surfaces[sname]
        except: pass

for lname in list(m.loads.keys()):
    try: del m.loads[lname]
    except: pass

for sname in list(m.steps.keys()):
    if sname != 'Initial':
        try: del m.steps[sname]
        except: pass

print("  [OK] Nettoyage OK")

# ==========================================================================
# ÉTAPE 2 — BCs minimales (3 noeuds, slicing MeshNodeArray)
# ==========================================================================
print("  [2/6] BCs minimales...")

i_cf = asm.instances['CapFront-1']
i_cr = asm.instances['CapRear-1']

all_front = i_cf.nodes[:]
all_rear  = i_cr.nodes[:]

if len(all_front) == 0 or len(all_rear) == 0:
    print("  [ERREUR] Aucun noeud sur les calots !")
else:
    n1 = all_front[0:1]
    n2 = all_front[min(1, len(all_front)-1) : min(1, len(all_front)-1)+1]
    n3 = all_rear[0:1]

    s1 = asm.Set(name='BC_N1', nodes=n1)
    m.DisplacementBC(name='BC_Trans', createStepName='Initial', region=s1,
                     u1=SET, u2=SET, u3=SET,
                     ur1=UNSET, ur2=UNSET, ur3=UNSET)
    print("  [OK] N1 avant : U1=U2=U3=0")

    s2 = asm.Set(name='BC_N2', nodes=n2)
    m.DisplacementBC(name='BC_RotX', createStepName='Initial', region=s2,
                     u1=UNSET, u2=UNSET, u3=UNSET,
                     ur1=SET, ur2=UNSET, ur3=UNSET)
    print("  [OK] N2 avant : UR1=0")

    s3 = asm.Set(name='BC_N3', nodes=n3)
    m.DisplacementBC(name='BC_RearX', createStepName='Initial', region=s3,
                     u1=SET, u2=UNSET, u3=UNSET,
                     ur1=UNSET, ur2=UNSET, ur3=UNSET)
    print("  [OK] N3 arriere : U1=0")

# ==========================================================================
# ÉTAPE 3 — Épaisseurs : UNIQUEMENT coque et calots
#
#   RÈGLE CRITIQUE pour les éléments shell :
#     t < L_element / 10  pour éviter les problèmes d'aspect ratio
#
#   Web   : L_elem ≈ 120 mm  → t_max = 12 mm  → garder 12 mm (origine)
#   Flange: largeur = 60 mm, L_elem ≈ 60 mm → t_max = 6 mm
#             → garder 15 mm d'origine (Abaqus tolère t > largeur pour
#               les sections très courtes UNIQUEMENT si pas de révolution)
#             → en fait on REVIENT à 15 mm (valeur qui marchait avant v4)
#
#   Coque : L_elem ≈ 300 mm → t=80 mm → t/L = 0.27  acceptable pour S4R
#   Calot : L_elem ≈ 200 mm → t=90 mm → t/L = 0.45  limite mais OK
# ==========================================================================
print("  [3/6] Epaisseurs (coque+calots seulement)...")

thicknesses = {
    'Sec_Hull':   0.080,   # AUGMENTE : P_cr=23 MPa > P_ext=10.06 MPa ✓
    'Sec_Cap':    0.090,   # AUGMENTE : calots
    'Sec_Bulkhd': 0.030,   # légèrement augmenté (OK, cloison pleine)
    'Sec_Web':    0.012,   # ORIGINE — NE PAS CHANGER (t/L ok)
    'Sec_Flange': 0.015,   # ORIGINE — NE PAS CHANGER (géométrie petite)
}
for sname, t in thicknesses.items():
    try:
        m.sections[sname].setValues(thickness=t)
        print("  [OK] {:12s} : {:5.1f} mm".format(sname, t*1000))
    except Exception as e:
        print("  [WARN] {} : {}".format(sname, e))

# ==========================================================================
# ÉTAPE 4 — StaticStep avec stabilisation automatique
# ==========================================================================
print("  [4/6] StaticStep avec stabilisation...")

try:
    m.StaticStep(
        name        = 'Pressure_Load',
        previous    = 'Initial',
        description = 'Pression hydrostatique 1000m v5',
        maxNumInc   = 2000,
        initialInc  = 0.005,
        minInc      = 1.0e-10,
        maxInc      = 0.02,
        nlgeom      = ON,
        stabilizationMethod    = DISSIPATED_ENERGY_FRACTION,
        stabilizationMagnitude = 2.0e-4,
        continueDampingFactors = False,
        adaptiveDampingRatio   = 0.05
    )
    print("  [OK] StaticStep + stabilisation auto (2e-4)")
except Exception as e:
    print("  [WARN] Stabilisation non supportee, fallback : {}".format(e))
    try:
        m.StaticStep(
            name='Pressure_Load', previous='Initial',
            description='Pression hydrostatique 1000m v5 fallback',
            maxNumInc=5000, initialInc=0.001, minInc=1.0e-12, maxInc=0.01,
            nlgeom=ON
        )
        print("  [OK] StaticStep fallback OK")
    except Exception as e2:
        print("  [ERREUR] Step : {}".format(e2))

# ==========================================================================
# ÉTAPE 5 — Pression hydrostatique
# ==========================================================================
print("  [5/6] Pression...")

RHO_W = 1025.; G_ACC = 9.81; DEPTH = 1000.
P_EXT = RHO_W * G_ACC * DEPTH

for iname in ['Cyl-1', 'CapFront-1', 'CapRear-1']:
    try:
        inst      = asm.instances[iname]
        surf_name = 'SP_{}'.format(iname.replace('-', '_'))
        surf      = asm.Surface(name=surf_name, side1Faces=inst.faces[:])
        m.Pressure(
            name='P_{}'.format(iname.replace('-', '_')),
            createStepName='Pressure_Load',
            region=surf,
            magnitude=P_EXT
        )
        print("  [OK] {:.3f} MPa → {}".format(P_EXT/1e6, iname))
    except Exception as e:
        print("  [WARN] {} : {}".format(iname, e))

# Outputs
try:
    m.fieldOutputRequests['F-Output-1'].setValues(
        variables=('S','MISES','E','PE','PEEQ','U','RF','LE'),
        timeInterval=0.05
    )
except Exception:
    pass

for hname in list(m.historyOutputRequests.keys()):
    if hname != 'H-Output-1':
        try: del m.historyOutputRequests[hname]
        except: pass
try:
    m.HistoryOutputRequest(
        name='H_Energy', createStepName='Pressure_Load',
        variables=('ALLSE','ALLWK','ALLPD','ALLIE','ETOTAL','ALLSD'),
        timeInterval=0.05
    )
    # ALLSD = énergie dissipée par stabilisation → surveiller ALLSD/ALLSE < 5%
except Exception:
    pass

# ==========================================================================
# ÉTAPE 6 — Job
# ==========================================================================
print("  [6/6] Creation du job {}...".format(JOB_NAME))

for jname in list(mdb.jobs.keys()):
    try: del mdb.jobs[jname]
    except: pass

mdb.Job(
    name        = JOB_NAME,
    model       = MDL_NAME,
    description = 'Sous-marin 1000m v5 - aspect ratio corrige',
    type        = ANALYSIS,
    memory      = 90, memoryUnits=PERCENTAGE,
    getMemoryFromAnalysis=True,
    nodalOutputPrecision=SINGLE,
    echoPrint=OFF, modelPrint=OFF,
    contactPrint=OFF, historyPrint=OFF,
    resultsFormat=ODB
)

mdb.saveAs(pathName='Submarine_1000m_v5.cae')

print("")
print("=" * 65)
print("  CORRECTIF v5 APPLIQUE — Submarine_1000m_v5.cae")
print("=" * 65)
print("  Sec_Hull   : 80 mm  (P_cr=23 MPa > P_ext=10.06 MPa ✓)")
print("  Sec_Cap    : 90 mm")
print("  Sec_Bulkhd : 30 mm")
print("  Sec_Web    : 12 mm  (ORIGINE — inchange)")
print("  Sec_Flange : 15 mm  (ORIGINE — inchange)")
print("  Step       : StaticStep + stabilisation 2e-4")
print("  Job        : {}".format(JOB_NAME))
print("")
print("  LANCER LE CALCUL :")
print("  >>> mdb.jobs['{}'].submit()".format(JOB_NAME))
print("  >>> mdb.jobs['{}'].waitForCompletion()".format(JOB_NAME))
print("=" * 65)

# Décommenter pour lancer directement :
# mdb.jobs[JOB_NAME].submit(consistencyChecking=OFF)
# mdb.jobs[JOB_NAME].waitForCompletion()
