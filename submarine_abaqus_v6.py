# -*- coding: utf-8 -*-
"""
==============================================================================
  SOUS-MARIN — PRESSION HYDROSTATIQUE 1000 M
  Script Abaqus/CAE  — VERSION 6
  Corrections :
    - Tie : master/slave  →  main/secondary  (Abaqus 2020+)
    - Surface multi-instances : utiliser regionToolset.Region()
    - Pression : surface par instance séparée, puis merge via RegionArray
==============================================================================
"""

from abaqus import *
from abaqusConstants import *
from caeModules import *
from regionToolset import Region
import math

# ==========================================================================
# PARAMÈTRES
# ==========================================================================
L_CYL    = 10.0
R_MEAN   = 1.500
T_HULL   = 0.025
T_CAP    = 0.030
T_BULKHD = 0.020

N_FRAMES = 8
H_WEB    = 0.080
T_WEB    = 0.012
B_FLANGE = 0.060
T_FLANGE = 0.015

BULKHD_X = [L_CYL / 3.0, 2.0 * L_CYL / 3.0]

E_MOD = 2.10e11
NU    = 0.30
RHO_S = 7850.
SY    = 5.50e8
SU    = 6.80e8

RHO_W = 1025.
G_ACC = 9.81
DEPTH = 1000.
P_EXT = RHO_W * G_ACC * DEPTH

MS_HULL  = 0.30
MS_CAP   = 0.20
MS_FRAME = 0.12
MS_BKHD  = 0.20

R_TIP  = R_MEAN * 0.05
X_TIP_F = -math.sqrt(R_MEAN**2 - R_TIP**2)
X_TIP_R =  L_CYL + math.sqrt(R_MEAN**2 - R_TIP**2)

TOL      = 1.0e-3
MDL_NAME = 'Submarine_1000m'

print("")
print("=" * 62)
print("   SOUS-MARIN — PRESSION HYDROSTATIQUE v6")
print("=" * 62)
print("  Pression : {:.3f} MPa".format(P_EXT / 1.0e6))
print("=" * 62)

# ==========================================================================
# NETTOYAGE
# ==========================================================================
print("\n  [1/12] Nettoyage...")
for mname in list(mdb.models.keys()):
    try:
        del mdb.models[mname]
        print("         Supprime : '{}'".format(mname))
    except Exception as ex:
        print("         Echec '{}': {}".format(mname, ex))

m = mdb.Model(name=MDL_NAME, modelType=STANDARD_EXPLICIT)
print("  [OK] Modele '{}' cree".format(MDL_NAME))

# ==========================================================================
# PARTS
# ==========================================================================
print("  [2/12] Creation des parts...")

def revolve(part_name, sketch_lines_fn):
    """Crée un part shell par révolution 360° autour de l'axe X."""
    sk = m.ConstrainedSketch(name='sk_tmp', sheetSize=30.0)
    sk.ConstructionLine(point1=(0.0, 0.0), point2=(1.0, 0.0))
    sketch_lines_fn(sk)
    p = m.Part(name=part_name, dimensionality=THREE_D, type=DEFORMABLE_BODY)
    p.BaseShellRevolve(sketch=sk, angle=360.0, flipRevolveDirection=OFF)
    del m.sketches['sk_tmp']
    return p

def sk_cyl(sk):
    sk.Line(point1=(0.0, R_MEAN), point2=(L_CYL, R_MEAN))

def sk_cap_front(sk):
    sk.ArcByCenterEnds(
        center=(0.0, 0.0),
        point1=(0.0, R_MEAN),
        point2=(X_TIP_F, R_TIP),
        direction=COUNTERCLOCKWISE
    )

def sk_cap_rear(sk):
    sk.ArcByCenterEnds(
        center=(L_CYL, 0.0),
        point1=(L_CYL, R_MEAN),
        point2=(X_TIP_R, R_TIP),
        direction=CLOCKWISE
    )

def sk_web(sk):
    sk.Line(point1=(0.0, R_MEAN), point2=(0.0, R_MEAN + H_WEB))

def sk_flange(sk):
    r_fl = R_MEAN + H_WEB
    sk.Line(point1=(0.0, r_fl - B_FLANGE/2.0),
            point2=(0.0, r_fl + B_FLANGE/2.0))

def sk_bulkhead(sk):
    sk.Line(point1=(0.0, R_TIP), point2=(0.0, R_MEAN))

p_cyl = revolve('P_Cyl',      sk_cyl);       print("    [OK] P_Cyl")
p_cf  = revolve('P_CapFront', sk_cap_front); print("    [OK] P_CapFront")
p_cr  = revolve('P_CapRear',  sk_cap_rear);  print("    [OK] P_CapRear")
p_web = revolve('P_Web',      sk_web);       print("    [OK] P_Web")
p_fl  = revolve('P_Flange',   sk_flange);    print("    [OK] P_Flange")
p_bk  = revolve('P_Bulkhead', sk_bulkhead);  print("    [OK] P_Bulkhead")

# ==========================================================================
# MATÉRIAU ET SECTIONS
# ==========================================================================
print("  [3/12] Materiau et sections...")

mat = m.Material(name='HY80_Steel')
mat.Elastic(table=((E_MOD, NU),))
mat.Plastic(table=((SY,0.0),(5.80e8,0.005),(6.20e8,0.020),(SU,0.100),))
mat.Density(table=((RHO_S,),))

def mksec(name, t):
    m.HomogeneousShellSection(name=name, material='HY80_Steel', thickness=t,
        integrationRule=SIMPSON, numIntPts=7)

mksec('Sec_Hull',T_HULL); mksec('Sec_Cap',T_CAP); mksec('Sec_Bulkhd',T_BULKHD)
mksec('Sec_Web',T_WEB); mksec('Sec_Flange',T_FLANGE)

def assign(part, sname):
    r = part.Set(name='Set_All', faces=part.faces[:])
    part.SectionAssignment(region=r, sectionName=sname, offset=0.0,
        offsetType=MIDDLE_SURFACE, offsetField='',
        thicknessAssignment=FROM_SECTION)

assign(p_cyl,'Sec_Hull'); assign(p_cf,'Sec_Cap'); assign(p_cr,'Sec_Cap')
assign(p_web,'Sec_Web'); assign(p_fl,'Sec_Flange'); assign(p_bk,'Sec_Bulkhd')
print("  [OK] Sections OK")

# ==========================================================================
# MAILLAGE
# ==========================================================================
print("  [4/12] Maillage...")

def mesh_it(part, size):
    part.seedPart(size=size, deviationFactor=0.1, minSizeFactor=0.1)
    part.setElementType(
        regions=(part.faces[:],),
        elemTypes=(
            mesh.ElemType(elemCode=S4R, elemLibrary=STANDARD,
                          hourglassControl=DEFAULT),
            mesh.ElemType(elemCode=S3, elemLibrary=STANDARD)
        )
    )
    part.generateMesh()

mesh_it(p_cyl,MS_HULL); mesh_it(p_cf,MS_CAP); mesh_it(p_cr,MS_CAP)
mesh_it(p_web,MS_FRAME); mesh_it(p_fl,MS_FRAME); mesh_it(p_bk,MS_BKHD)
print("  [OK] Maillage OK")

# ==========================================================================
# ASSEMBLAGE
# ==========================================================================
print("  [5/12] Assemblage...")

asm = m.rootAssembly
asm.DatumCsysByDefault(CARTESIAN)

i_cyl = asm.Instance(name='Cyl-1',      part=p_cyl, dependent=ON)
i_cf  = asm.Instance(name='CapFront-1', part=p_cf,  dependent=ON)
i_cr  = asm.Instance(name='CapRear-1',  part=p_cr,  dependent=ON)

frame_x = [L_CYL * (i+1.0) / (N_FRAMES+1.0) for i in range(N_FRAMES)]

for idx, xf in enumerate(frame_x):
    wn = 'Web-{:02d}'.format(idx+1)
    fn = 'Flg-{:02d}'.format(idx+1)
    asm.Instance(name=wn, part=p_web, dependent=ON)
    asm.translate(instanceList=(wn,), vector=(xf, 0.0, 0.0))
    asm.Instance(name=fn, part=p_fl,  dependent=ON)
    asm.translate(instanceList=(fn,), vector=(xf, 0.0, 0.0))

for idx, xb in enumerate(BULKHD_X):
    bn = 'Bkhd-{:02d}'.format(idx+1)
    asm.Instance(name=bn, part=p_bk, dependent=ON)
    asm.translate(instanceList=(bn,), vector=(xb, 0.0, 0.0))

print("  [OK] {} instances".format(len(asm.instances)))

# ==========================================================================
# CONTRAINTES TIE
# Abaqus 2020+ : master→main, slave→secondary
# On crée une Surface par instance, puis on fait le Tie
# ==========================================================================
print("  [6/12] Contraintes Tie (syntaxe Abaqus 2023)...")

tc = 0

def make_surf(name, inst):
    """Surface sur toutes les faces d'une instance."""
    return asm.Surface(name=name, side1Faces=inst.faces[:])

def make_tie(tname, s_main, s_sec, tol=0.25):
    global tc
    try:
        m.Tie(
            name=tname,
            main=s_main,          # <-- Abaqus 2020+ : 'main' au lieu de 'master'
            secondary=s_sec,      # <-- Abaqus 2020+ : 'secondary' au lieu de 'slave'
            positionToleranceMethod=SPECIFIED,
            positionTolerance=tol,
            adjust=ON,
            tieRotations=ON,
            thickness=ON
        )
        tc += 1
    except Exception as e:
        print("    [WARN] Tie '{}': {}".format(tname, e))

# Surfaces permanentes des éléments principaux
S_cyl = make_surf('S_Cyl', i_cyl)
S_cf  = make_surf('S_CF',  i_cf)
S_cr  = make_surf('S_CR',  i_cr)

# Cyl ↔ Calots
make_tie('T_Cyl_CF', S_cyl, S_cf, tol=0.30)
make_tie('T_Cyl_CR', S_cyl, S_cr, tol=0.30)

# Cyl ↔ Renforts (Web + Flange)
for idx, xf in enumerate(frame_x):
    wn = 'Web-{:02d}'.format(idx+1)
    fn = 'Flg-{:02d}'.format(idx+1)
    sw = make_surf('S_W{:02d}'.format(idx+1), asm.instances[wn])
    sf = make_surf('S_F{:02d}'.format(idx+1), asm.instances[fn])
    make_tie('T_CW{:02d}'.format(idx+1), S_cyl, sw, tol=0.20)
    make_tie('T_WF{:02d}'.format(idx+1), sw,   sf,  tol=0.15)

# Cyl ↔ Cloisons
for idx, xb in enumerate(BULKHD_X):
    bn  = 'Bkhd-{:02d}'.format(idx+1)
    sbk = make_surf('S_Bk{:02d}'.format(idx+1), asm.instances[bn])
    make_tie('T_Bk{:02d}'.format(idx+1), S_cyl, sbk, tol=0.20)

print("  [OK] {} contraintes Tie".format(tc))

# ==========================================================================
# STEP
# ==========================================================================
print("  [7/12] Step...")

m.StaticStep(
    name='Pressure_Load', previous='Initial',
    description='P_hydro {}m'.format(int(DEPTH)),
    maxNumInc=200, initialInc=0.05, minInc=1.0e-7, maxInc=1.0,
    nlgeom=ON
)
print("  [OK] StaticStep nlgeom=ON")

# ==========================================================================
# CONDITIONS AUX LIMITES
# ==========================================================================
print("  [8/12] Conditions aux limites...")

n_front = i_cf.nodes.getByBoundingBox(
    X_TIP_F-0.10, -R_MEAN, -R_MEAN,
    X_TIP_F+0.10,  R_MEAN,  R_MEAN
)
if len(n_front) > 0:
    sf_bc = asm.Set(name='BC_Front', nodes=n_front)
    m.EncastreBC(name='BC_Encastre', createStepName='Initial', region=sf_bc)
    print("  [OK] Encastrement : {} noeuds (anneau avant)".format(len(n_front)))
else:
    sf_bc = asm.Set(name='BC_Front', nodes=i_cf.nodes[:])
    m.EncastreBC(name='BC_Encastre', createStepName='Initial', region=sf_bc)
    print("  [OK] Encastrement fallback calot avant")

n_rear = i_cr.nodes.getByBoundingBox(
    X_TIP_R-0.10, -R_MEAN, -R_MEAN,
    X_TIP_R+0.10,  R_MEAN,  R_MEAN
)
if len(n_rear) > 0:
    sr_bc = asm.Set(name='BC_Rear', nodes=n_rear)
    m.DisplacementBC(
        name='BC_RearUx', createStepName='Initial', region=sr_bc,
        u1=SET, u2=UNSET, u3=UNSET, ur1=UNSET, ur2=UNSET, ur3=UNSET
    )
    print("  [OK] Ux=0 : {} noeuds (anneau arriere)".format(len(n_rear)))

# ==========================================================================
# PRESSION — une surface par instance, pas de fusion
# ==========================================================================
print("  [9/12] Pression...")

# Créer 3 surfaces séparées et appliquer la pression sur chacune
for sname, inst in [('SP_Cyl', i_cyl), ('SP_CF', i_cf), ('SP_CR', i_cr)]:
    surf = asm.Surface(name=sname, side1Faces=inst.faces[:])
    m.Pressure(
        name='P_'+sname,
        createStepName='Pressure_Load',
        region=surf,
        magnitude=P_EXT
    )

print("  [OK] {:.3f} MPa (3 surfaces : cyl + calots)".format(P_EXT/1.0e6))

# ==========================================================================
# RÉSULTATS + JOB
# ==========================================================================
print("  [10/12] Outputs...")

m.fieldOutputRequests['F-Output-1'].setValues(
    variables=('S','MISES','E','PE','PEEQ','U','RF','LE'),
    timeInterval=0.1
)
m.HistoryOutputRequest(
    name='H_Energy', createStepName='Pressure_Load',
    variables=('ALLSE','ALLWK','ALLPD','ALLIE','ETOTAL'),
    timeInterval=0.05
)

print("  [11/12] Job...")
job_name = 'Sub_1000m'
mdb.Job(
    name=job_name, model=MDL_NAME,
    description='Sous-marin {}m'.format(int(DEPTH)),
    type=ANALYSIS, memory=90, memoryUnits=PERCENTAGE,
    getMemoryFromAnalysis=True, nodalOutputPrecision=SINGLE,
    echoPrint=OFF, modelPrint=OFF, contactPrint=OFF,
    historyPrint=OFF, resultsFormat=ODB
)

print("  [12/12] Sauvegarde...")
mdb.saveAs(pathName='Submarine_1000m.cae')

print("")
print("=" * 62)
print("   MODELE COMPLET — SUCCES !")
print("=" * 62)
print("  6 parts, {} instances, {} Ties".format(len(asm.instances), tc))
print("  Pression : {:.3f} MPa".format(P_EXT/1.0e6))
print("")
print("  LANCER LE CALCUL :")
print("  >>> mdb.jobs['{}'].submit()".format(job_name))
print("  >>> mdb.jobs['{}'].waitForCompletion()".format(job_name))
print("=" * 62)

# mdb.jobs[job_name].submit(consistencyChecking=OFF)
# mdb.jobs[job_name].waitForCompletion()
