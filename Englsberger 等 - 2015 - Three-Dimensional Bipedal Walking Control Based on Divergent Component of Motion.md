IEEETRANSACTIONSONROBOTICS,VOL.31,NO.2,APRIL2015 355
Three-Dimensional Bipedal Walking Control Based
on Divergent Component of Motion
JohannesEnglsberger,ChristianOtt,andAlinAlbu-Scha¨ffer
Abstract—Inthispaper,theconceptofdivergentcomponentof
motion (DCM, also called “Capture Point”) is extended to 3-D.
We introduce the “Enhanced Centroidal Moment Pivot point”
(eCMP) and the “Virtual Repellent Point” (VRP), which allow
fortheencodingofbothdirectionandmagnitudeoftheexternal
forces and the total force (i.e., external plus gravitational forces)
actingontherobot.BasedoneCMP,VRP,andDCM,wepresent
methodsforreal-timeplanningandtrackingcontrolofDCMtra-
jectoriesin3-D.ThebasicDCMtrajectorygeneratorisextendedto
producecontinuouslegforceprofilesandtofacilitatetheuseoftoe-
offmotionduringdoublesupport.Therobustnessoftheproposed
controlframeworkisthoroughlyexamined,anditscapabilitiesare
verifiedbothinsimulationsandexperiments.
Index Terms—Bipedal robots, capture point, divergent
componentofmotion,roughterrain,walkingcontrol. Fig.1. Left:DCMaspointin3-Dspace.Right:Atlasrobot[5]walkingover
hillygroundinGazebosimulation(duringDARPA’sVRC).
I. INTRODUCTION
THE basic challenge in robotic locomotion is how to ma- Pendulum(LIP)model[3]followsthisidea,itstorque-freebase
neuver the robot’s center of mass (CoM) through space. joint being the mentioned focus point. Using (1) and the hori-
ThedynamicsoftheCoMmotionisdecoupledfromtherestof zontalLIPaccelerationx¨ = g (x −p )[4],thetotal
therobotdynamics[1],[2]andisonlyaffectedbygravitational 3-DforceactingontheCo x M y ca z n − b p e z exp x r y essed x a y s
forceF andexternalforcesF (Newton’ssecondlaw): ⎡ ⎤ ⎡ ⎤
g ext 0 x−p
x
1 1 1 ⎢ ⎥ mg mg ⎢ ⎥
x¨= m F = m (F g +F ext )=g+ m F ext (1) F LIP =⎣ 0 ⎦+ z−p (x−p)= z−p ⎣y−p y ⎦
(cid:8) z(cid:9)(cid:10) (cid:11) z
a
w
c
h
c
e
e
r
l
e
er
m
ati
i
o
s
n
t
,
h
g
er
=
ob
[
o
0
t’s
0
total
−
m
g
a
]
s
T
s,
i
x¨
s t
=
he
[x¨
grav
y¨
itat
z¨
io
]T
na
i
l
s
a
th
c
e
ce
C
le
o
r
M
a-
(cid:8) − (cid:9) m (cid:10) g (cid:11) Fext 0
Fg
tionvector,andg isthegravitationalconstant.Thereexistsan (2)
infinite number of time-transient total forces F(t) for which where x=[x y z]T and p=[p p p ]T denote CoM posi-
x y z
the CoM moves from an initial point x in space to a final tion and LIP base joint coordinates. The vertical components
0
point x . The main problem regarding bipedal locomotion of F and F cancel each other so that z¨=0 holds. Note:
end g ext
is that, in order to be physically feasible, the external forces the term mg is constant. Due to torque-free base and point
z−pz
acting on the robot have to pass through the base of support mass assumption, all forces pass through CoM and LIP base
(e.g., convex hull of robot’s stance feet). A standard tracking joint,i.e.,thelattercanbeseenasafocuspointofallexternal
controller which aims at achieving a control force of the form forces.Forwalkingcontrol,theZeroMomentPoint(ZMP,[6])
F =k (x −x)+k (x˙ −x˙)+mx¨ disregards this physi- isoftenassumedtobeequivalenttotheLIPbasejointpandis
p d d d d
calconstraint.Oneideatosolvethisfeasibilityproblemisthe designedtobewithinthefoot.Inarealrobot,resultingZMPs
following: Instead of checking if the external forces intersect generally deviate from the planned focus points due to model
the base of support, a point of intersection (focus of all lines inaccuracies,butoftennotfarenoughtomaketherobottiltand
ofactionofexternalforces)isdesignedandrelatedtoacorre- fall. This way, preplanning a feasible set of focus points (e.g.,
lating force via an appropriate force law. The Linear Inverted ZMPs) is a successful method for bipedal gait generation and
control: Mitobe et al. [7] obtain smooth robot CoM manipu-
Manuscript received December 5, 2014; accepted February 6, 2015. Date lation based on real-time ZMP control. Stephens and Atkeson
of publication March 18, 2015; date of current version April 2, 2015. This
[8]presentaModelPredictiveControl(MPC)methodforstep
paperwasrecommendedforpublicationbyAssociateEditorP.-B.Wieberand
Editor A. Kheddar upon evaluation of the reviewers’ comments. This work adjustmentandpushrecovery.Wieber[9]proposesatrajectory
wassupportedbytheInitiativeandNetworkingFundofHelmholtzAssociation free linear MPC scheme, allowing for compensation of strong
throughaHelmholtzYoungInvestigatorsGroupunderGrantVH-NG-808.
perturbations.NishiwakiandKagami[10]generatedynamically
The authors are with the Institute of Robotics and Mechatronics, Ger-
manAerospaceCenter(DLR),82234Wessling,Germany(e-mail:Johannes. stable walking patterns by frequently updating a preview con-
englsberger@dlr.de;christian.ott@dlr.de;Alin.Albu-Schaeffer@dlr.de). troller.Sugihara[11]introducestheBestCOM-ZMPRegulator
Colorversionsofoneormoreofthefiguresinthispaperareavailableonline
facilitatingstepadjustmentofbipedalrobots.Kajitaetal.[12]
athttp://ieeexplore.ieee.org.
DigitalObjectIdentifier10.1109/TRO.2015.2405592 demonstratewalkingonunevenpavement.
1552-3098©2015IEEE.Personaluseispermitted,butrepublication/redistributionrequiresIEEEpermission.
Authorized licensed use limited tSoe: eJahptatpn: /A/wdvwawnc.ieede eI.nosrtgit/uptueb olfi cSactiieonncses atanndd Taredcsh/.p Dubolwicnalotiaodnesd/r iognh tJsu/inned 0ex6,.2h0tm26l faotr 0m7:o4r0e:3in7f UorTmCa ftrioomn. IEEE Xplore. Restrictions apply.

| 356 |     |     |     |     |     |     |     | IEEETRANSACTIONSONROBOTICS,VOL.31,NO.2,APRIL2015 |     |     |     |     |     |     |
| --- | --- | --- | --- | --- | --- | --- | --- | ------------------------------------------------ | --- | --- | --- | --- | --- | --- |
Several previous works [13]–[21] propose to split the CoM II. FUNDAMENTALS
dynamicsintoastableandanunstablepart.Thestatevariable
A. DivergentComponentofMotion
| related to | the unstable | part | of the | dynamics | has | been referred |     |     |     |     |     |     |     |     |
| ---------- | ------------ | ---- | ------ | -------- | --- | ------------- | --- | --- | --- | --- | --- | --- | --- | --- |
toas“(instantaneous)CapturePoint”byPrattandKoolenetal. Motivated by the performance of Capture Point control in
[18]and[19]andbythedefinitionoftheCapturePoint(or2-D
| [14]–[16], | “Extrapolated |     | Center of | Mass” | by Hof | et al. [13], |     |     |     |     |     |     |     |     |
| ---------- | ------------- | --- | --------- | ----- | ------ | ------------ | --- | --- | --- | --- | --- | --- | --- | --- |
and “Divergent Component of Motion” (DCM) by Takenaka DCM)in[14]and[17],weintroducedthe3-DDCMin[22]
| et al. [17]. | Motivated | by  | the works | of Pratt | et al., | in [18] and |     |     |     |          |     |     |     |     |
| ------------ | --------- | --- | --------- | -------- | ------- | ----------- | --- | --- | --- | -------- | --- | --- | --- | --- |
|              |           |     |           |          |         |             |     |     |     | ξ =x+bx˙ |     |     |     | (3) |
[19]wehadusedtheterm“CapturePoint”fortheDCM.Yetin
[22],wedepictedasignificantdifferencebetweentheCapture
|     |     |     |     |     |     |     | where | ξ =[ξ | ,ξ ,ξ | ]T is the | DCM, | x=[x,y,z]T |     | and x˙ = |
| --- | --- | --- | --- | --- | --- | --- | ----- | ----- | ----- | --------- | ---- | ---------- | --- | -------- |
x y z
| Point(pointonthegroundwheretherobothastosteptocome |     |     |     |     |     |     | [x˙,y˙,z˙]T |     |     |     |     |     |     |     |
| -------------------------------------------------- | --- | --- | --- | --- | --- | --- | ----------- | --- | --- | --- | --- | --- | --- | --- |
aretheCoMpositionandvelocityandbisthetime-
| to a stop | asymptotically) |     | and the | DCM, | as the | DCM is not |     |     |     |     |     |     |     |     |
| --------- | --------------- | --- | ------- | ---- | ------ | ---------- | --- | --- | --- | --- | --- | --- | --- | --- |
constantoftheDCMdynamics.Notethesimilarityof(3)tothe
restrictedtothegroundplane,butisapointin3-D[seeFig.1
|     |     |     |     |     |     |     | state transformation |     |     | that Slotine | and | Li [26] | use for | adaptive |
| --- | --- | --- | --- | --- | --- | --- | -------------------- | --- | --- | ------------ | --- | ------- | ------- | -------- |
(left)].For2-Dconsiderations(constantCoMheight),Capture
|           |     |            |           |     |             |         | control.   | In contrast | with     | the | definition | of the | Capture | Point in     |
| --------- | --- | ---------- | --------- | --- | ----------- | ------- | ---------- | ----------- | -------- | --- | ---------- | ------ | ------- | ------------ |
| Point and | DCM | (projected | to floor) | are | equivalent, | but not |            |             |          |     |            |        |         |              |
|           |     |            |           |     |             |         | [13]–[19], | in          | (3), the | DCM | is defined | as a   | point   | at a certain |
for3-D.
|     |     |     |     |     |     |     | distance | in front | of the | CoM | (see Fig. | 1), i.e., | it is | generally |
| --- | --- | --- | --- | --- | --- | --- | -------- | -------- | ------ | --- | --------- | --------- | ----- | --------- |
TheuseoftheLIPmodelforbipedalwalkingcontrolistyp-
notlocatedontheground.Byreordering(3),wecanderivethe
| icallyrestrictedtohorizontalmotionsoftheCoM(z |     |     |     |     |     | =const). |     |     |     |     |     |     |     |     |
| --------------------------------------------- | --- | --- | --- | --- | --- | -------- | --- | --- | --- | --- | --- | --- | --- | --- |
CoMdynamics
Thismotivatesthederivationofmethods,whicharenotlimited
| toconstantCoMandfloorheight.Kajitaetal.[4]introducethe |     |     |     |     |     |     |     |     |     |     | 1      |     |     |     |
| ------------------------------------------------------ | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | ------ | --- | --- | --- |
|                                                        |     |     |     |     |     |     |     |     |     | =−  | (x−ξ). |     |     |     |
| 3-DLIPMode,whichconstrainstheCoMtobeona(notneces-      |     |     |     |     |     |     |     |     |     | x˙  |        |     |     | (4) |
b
sarilyhorizontal)plane.Theypresentexperimentsforwalking
|           |              |     |             |           |     |               | This shows | that      | the CoM | has       | a stable | first-order     | dynamics | for     |
| --------- | ------------ | --- | ----------- | --------- | --- | ------------- | ---------- | --------- | ------- | --------- | -------- | --------------- | -------- | ------- |
| on spiral | stairs. Zhao | and | Sentis [23] | introduce |     | the Prismatic |            |           |         |           |          |                 |          |         |
|           |              |     |             |           |     |               | b>0        | (i.e., it | follows | the DCM). | By       | differentiating |          | (3) and |
InvertedPendulumdynamicsandsolveitnumericallytoallow
inserting(4)and(1),wefindtheDCMdynamics
| for 3-D                                                  | foot placement | planning |        | on uneven      | ground | surfaces.   |     |     |      |     |     |     |     |     |
| -------------------------------------------------------- | -------------- | -------- | ------ | -------------- | ------ | ----------- | --- | --- | ---- | --- | --- | --- | --- | --- |
| Yet, lateral                                             | foot-placement |          | cannot | be predefined, |        | but depends |     |     |      |     |     |     |     |     |
|                                                          |                |          |        |                |        |             |     |     |      | 1   | 1   | b   |     |     |
|                                                          |                |          |        |                |        |             |     |     | ξ˙=− | x+  | ξ+  | F . |     |     |
| onthesagittaldynamics.Also,themethodisrestrictedtoground |                |          |        |                |        |             |     |     |      |     |     |     |     | (5) |
|                                                          |                |          |        |                |        |             |     |     |      | b   | b   | m   |     |     |
surfaceswithlaterallyconstantheights.
|     |     |     |     |     |     |     | ThisshowsthatF |     | directlyinfluencestheDCMdynamics. |     |     |     |     |     |
| --- | --- | --- | --- | --- | --- | --- | -------------- | --- | --------------------------------- | --- | --- | --- | --- | --- |
In[22],wepresentedamethodforbipedalgaitplanningand
control on uneven terrain that overcomes the aforementioned Remark1: Due to the linearity of a general (multibody)
restrictions. Yet, that method leads to discontinuous desired robot’sCoMdynamics(1),theequationsandcontrollaws,de-
legforcesandthusdesiredjointtorques,whichcancauseper- rived in this and all following sections, hold for general free-
turbations in the actuation system. Therefore, we propose a floatingrobotmodelsandnotonlyforsimplifiedmodels,such
astelescopicorLIP.
| method for | generating | continuous |     | double | support | (CDS) tra- |     |     |     |     |     |     |     |     |
| ---------- | ---------- | ---------- | --- | ------ | ------- | ---------- | --- | --- | --- | --- | --- | --- | --- | --- |
jectories,which—similartothe“Multi-ContactTransitions”in
| [23]—results | in smooth | Enhanced |     | Centroidal | Moment | Pivot |     |     |     |     |     |     |     |     |
| ------------ | --------- | -------- | --- | ---------- | ------ | ----- | --- | --- | --- | --- | --- | --- | --- | --- |
B. EnhancedCentroidalMomentPivotPoint
| point (eCMP) | and | related | leg force | profiles. | The | use of toe- |            |     |         |            |            |     |          |         |
| ------------ | --- | ------- | --------- | --------- | --- | ----------- | ---------- | --- | ------- | ---------- | ---------- | --- | -------- | ------- |
|              |     |         |           |           |     |             | Generally, |     | a robot | is subject | to gravity | and | external | forces. |
offmotionfacilitatesenergyefficient[24]andhuman-like[25]
walking. Thus, we extend the CDS trajectory generator to a As proposed in Section I, we design external forces being ap-
propriateforthelocomotiontaskwhilefulfillingthefeasibility
| heel-to-toe | (HT) | trajectory | generator, | in  | which | the eCMP | is  |     |     |     |     |     |     |     |
| ----------- | ---- | ---------- | ---------- | --- | ----- | -------- | --- | --- | --- | --- | --- | --- | --- | --- |
constraint(CoPinbaseofsupport).Tosimplifythisdesignpro-
| shifted from | heel | to toe | during single | support | (SS). | This al- |     |     |     |     |     |     |     |     |
| ------------ | ---- | ------ | ------------- | ------- | ----- | -------- | --- | --- | --- | --- | --- | --- | --- | --- |
cess,wemakeuseofaforce-to-pointtransformationsimilaras
lowsforearlytoe-offmotions,increasingthemaximumachiev-
|                                                        |     |     |     |     |     |     | intheLIPmodel.Remember |     |     |     | thattheterm |      | mg in(2)iscon- |     |
| ------------------------------------------------------ | --- | --- | --- | --- | --- | --- | ---------------------- | --- | --- | --- | ----------- | ---- | -------------- | --- |
| ablesteplengthandheight.Additionally,inthispaper,weex- |     |     |     |     |     |     |                        |     |     |     |             | z−pz |                |     |
tendthestudyfrom[22]byarobustnessanalysisoftheDCM stant.Thismotivatestheencodingofexternalforcesinasimple
repellingforcelaw(lineardependence),basedonthedifference
| tracking | controller | with respect | to  | CoM error, | constant | exter- |     |     |     |     |     |     |     |     |
| -------- | ---------- | ------------ | --- | ---------- | -------- | ------ | --- | --- | --- | --- | --- | --- | --- | --- |
oftheCoMandtheso-calledeCMP:
| nal perturbation |     | force, mass | estimation |     | error, | and unknown |     |     |     |        |      |     |     |     |
| ---------------- | --- | ----------- | ---------- | --- | ------ | ----------- | --- | --- | --- | ------ | ---- | --- | --- | --- |
| forcelag.        |     |             |            |     |        |             |     |     |     | =s(x−r |      |     |     |     |
|                  |     |             |            |     |        |             |     |     | F   | ext    | ecmp | )   |     | (6) |
Thepaperisorganizedasfollows.InSectionII,weintroduce
the3-DDCM,theeCMP,andVRP,whichtheproposedcontrol
wheres>0isaconstant,whichwedeterminelater.TheeCMP
frameworkisbasedon.InSectionIII,weprovidemethodsfor iscloselyrelatedtotheCMP[27]butnotrestrictedtothefoot
DCMtrajectorygeneration,whichareextendedinSectionIVto
planeorgroundsurface.Thisallowsforencodingofnotonlythe
producecontinuousdoublesupport(CDS)andheel-to-toe(HT) directionofthesumofexternalforces,butalsoitsmagnitude.
transitions.Wepresentamethodfor3-DDCMtrackingcontrol TheCMPislocatedattheintersectionofthelinebetweenCoM
inSectionVandanalyzeitsrobustnessinSectionVI.Section
andeCMPwiththegroundsurface(seeFig.2).Thetotalforce
VIIoutlinesafeasiblemappingofthedesiredcontrolforces.In actingontheCoMis
SectionVIII,wedescribevarioussimulationsandexperiments.
=s(x−r
| SectionIXconcludesthepaper. |     |     |     |     |     |     |     | F   | =F ext | +F g |     | ecmp )+mg. |     | (7) |
| --------------------------- | --- | --- | --- | --- | --- | --- | --- | --- | ------ | ---- | --- | ---------- | --- | --- |
Authorized licensed use limited to: Japan Advanced Institute of Science and Tech. Downloaded on June 06,2026 at 07:40:37 UTC from IEEE Xplore.  Restrictions apply.

ENGLSBERGERetal.:THREE-DIMENSIONALBIPEDALWALKINGCONTROLBASEDONDIVERGENTCOMPONENTOFMOTION 357
Fig.2. ForceencodingviaeCMPandVRP.Thefigureshowsaplanarexample
case.TheeCMPencodestheexternalforcesFextvia(17).TheVRPencodes Fig.3. Pointcorrelationsforgeneralrobotdynamics.TheCMPisfoundat
theintersectionofthelineCoM-to-eCMPwiththeground.Thelineofaction
thesumofallforces(gravityandexternalforces)Fvia(18)andislocatedata
verticaloffsetΔzvrpabovetheeCMP.Notethatbymeansofappropriatescaling lactoftheexternalforcecanbeshiftedbymeansofatorqueτaroundtheCoM
(lengthofforcearrowequalsΔzvrp/(mg)timesforcemagnitude),theforce sothattheCoPdoesgenerallynotcoincidewiththeCMP.
vectorscangeometricallyberelatedtocorrespondingpointdistances[compare
with(17)]and(18). With (7), (10), and (11), we find the correlation between the
|     |     |     |     |     |     |     |     | totalforceF | actingontheCoMandtheVRPas |     |     |     |     |     |     |
| --- | --- | --- | --- | --- | --- | --- | --- | ----------- | ------------------------- | --- | --- | --- | --- | --- | --- |
Inserting(7)into(5),wefindtheDCMdynamics
|     |     | (cid:12) | (cid:13) |     |     |        |     |         |          |             | m    |             |     |         |         |
| --- | --- | -------- | -------- | --- | --- | ------ | --- | ------- | -------- | ----------- | ---- | ----------- | --- | ------- | ------- |
|     |     |          |          |     |     |        |     |         |          | F =         | (x−r |             | ).  |         | (13)    |
|     |     | bs       | 1        | 1   | bs  |        |     |         |          |             | b2   | vrp         |     |         |         |
|     | ξ˙= |          | −        | x+  | ξ−  | r +bg. | (8) |         |          |             |      |             |     |         |         |
|     |     | m        | b        |     | b m | ecmp   |     |         |          |             |      |             |     |         |         |
|     |     |          |          |     |     |        |     | We find | that the | VRP encodes |      | the effects | of  | gravity | and all |
Thisshowsthatthestatesxandξareingeneralcoupled.How- externalforcesinasinglepoint.
| ever,bychoosings= |     |     | m,wecandecoupletheDCMdynamics |     |     |     |     |     |     |     |     |     |     |     |     |
| ----------------- | --- | --- | ----------------------------- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
b2
| fromtheCoMdynamics: |     |     |     |     |        |      |     | D. FundamentalResults |             |            |           |          |         |               |          |
| ------------------- | --- | --- | --- | --- | ------ | ---- | --- | --------------------- | ----------- | ---------- | --------- | -------- | ------- | ------------- | -------- |
|                     |     |     | 1   | 1   |        |      |     | In the                | following,  | we         | summarize | the      | results | of            | the pre- |
|                     |     |     | ξ˙= | ξ−  |        |      |     |                       |             |            |           |          |         |               |          |
|                     |     |     |     |     | r ecmp | +bg. | (9) |                       |             |            |           |          |         |               |          |
|                     |     |     | b   | b   |        |      |     | vious sections        | and         | give       | some      | comments | on      | the parameter |          |
|                     |     |     |     |     |        |      |     | choice. In            | our control | framework, |           | we       | use     | the vertical  | off-     |
ThisdecouplingoftheDCMdynamicsfromtheCoMdynam-
ics is crucial for our controller design (see Section V), which set Δz vrp >0 between eCMP and VRP as a design vari-
|      |            |     |          |     |          |       |             | able. It can | be approximately |        | interpreted |           | as average |              | height of |
| ---- | ---------- | --- | -------- | --- | -------- | ----- | ----------- | ------------ | ---------------- | ------ | ----------- | --------- | ---------- | ------------ | --------- |
| only | stabilizes | the | unstable | DCM | dynamics | while | leaving the |              |                  |        |             |           |            |              |           |
|      |            |     |          |     |          |       |             | the CoM      | over the         | ground | and         | is chosen | based      | on kinematic |           |
naturallystableCoMdynamicsunaffected.Theequationforthe
|     |     |     |     |     |     |     |     | considerations. | In  | the whol(cid:16)e | paper, | the | DCM | time | constant |
| --- | --- | --- | --- | --- | --- | --- | --- | --------------- | --- | ----------------- | ------ | --- | --- | ---- | -------- |
sumofexternalforcesbecomes
|     |     |     |     |        |      |     |      | can be substituted |     | by b= | Δz       | /g. | The | DCM definition |     |
| --- | --- | --- | --- | ------ | ---- | --- | ---- | ------------------ | --- | ----- | -------- | --- | --- | -------------- | --- |
|     |     |     |     | m      |      |     |      |                    |     |       |          | vrp |     |                |     |
|     |     |     | F   | = (x−r |      | ).  | (10) |                    |     |       |          |     |     |                |     |
|     |     |     | ext |        | ecmp |     |      | becomes            |     |       |          |     |     |                |     |
|     |     |     |     | b2     |      |     |      |                    |     |       | (cid:17) |     |     |                |     |
Remark2: To emphasize the generality of the concept of ξ =x+ Δz /g x˙ (14)
vrp
| eCMP, | we  | use the | term | “external | force” | (F ) throughout | the |     |     |     |     |     |     |     |     |
| ----- | --- | ------- | ---- | --------- | ------ | --------------- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
ext
andtheDCMdynamics(12)finallybecomes
| paper. | For | bipedal | locomotion, |     | this term | may be | replaced by |     |     |     |     |     |     |     |     |
| ------ | --- | ------- | ----------- | --- | --------- | ------ | ----------- | --- | --- | --- | --- | --- | --- | --- | --- |
(cid:18)
| “legforce”(F |     | )withoutfurtheradaptions. |     |     |     |     |     |     |     |     |     |      |     |     |      |
| ------------ | --- | ------------------------- | --- | --- | --- | --- | --- | --- | --- | --- | --- | ---- | --- | --- | ---- |
|              |     | leg                       |     |     |     |     |     |     |     | ξ˙= | g   |      |     |     |      |
|              |     |                           |     |     |     |     |     |     |     |     |     | (ξ−r | ).  |     | (15) |
|              |     |                           |     |     |     |     |     |     |     |     | Δz  |      | vrp |     |      |
vrp
| C. VirtualRepellentPoint |     |     |     |     |     |     |     | (cid:16) |     |     |     |     |     |     |     |
| ------------------------ | --- | --- | --- | --- | --- | --- | --- | -------- | --- | --- | --- | --- | --- | --- | --- |
Tosimplify(9)evenmore,weintroducetheso-calledVirtual Since g/Δz vrp >0,theDCMhasanunstablefirst-orderdy-
namics(itis“pushed”bytheVRP),whereastheCoMfollows
RepellentPoint(VRP)as
theDCMwiththestablefirst-orderdynamics
|     |      | (cid:14) |     | (cid:15) |      | (cid:14) | (cid:15) |     |     |          |        |        |     |     |      |
| --- | ---- | -------- | --- | -------- | ---- | -------- | -------- | --- | --- | -------- | ------ | ------ | --- | --- | ---- |
|     |      |          |     | T        |      |          | T        |     |     | (cid:18) |        |        |     |     |      |
| r   | =r   | +        | 0 0 | b2g      | =r   | + 0 0    | Δz       | .   |     |          |        |        |     |     |      |
| vrp | ecmp |          |     |          | ecmp |          | vrp      |     |     |          | g      |        |     |     |      |
|     |      |          |     |          |      |          | (11)     |     |     | x˙ =−    |        | (x−ξ). |     |     | (16) |
|     |      |          |     |          |      |          |          |     |     |          | Δz vrp |        |     |     |      |
Thex-andy-componentsoftheeCMPandtheVRPareequal.
Theirverticalcomponentsz andz differbyΔz =b2g. The eCMP encodes the external forces acting on the
|                                    |     |     |     | ecmp | vrp |     | vrp |       |     |     |     |     |     |     |     |
| ---------------------------------- | --- | --- | --- | ---- | --- | --- | --- | ----- | --- | --- | --- | --- | --- | --- | --- |
| With(11),werewritetheDCMdynamicsas |     |     |     |      |     |     |     | robot |     |     |     |     |     |     |     |
m g
|     |     |     |     | 1    |     |     |      |     |     |     |      | (x−r |      |     |      |
| --- | --- | --- | --- | ---- | --- | --- | ---- | --- | --- | --- | ---- | ---- | ---- | --- | ---- |
|     |     |     | ξ˙= | (ξ−r |     | ).  | (12) |     |     | F = |      |      | ).   |     | (17) |
|     |     |     |     |      | vrp |     |      |     |     | ext | Δ z  |      | ecmp |     |      |
|     |     |     |     | b    |     |     |      |     |     |     | v rp |      |      |     |      |
Authorized licensed use limited to: Japan Advanced Institute of Science and Tech. Downloaded on June 06,2026 at 07:40:37 UTC from IEEE Xplore.  Restrictions apply.

358 IEEETRANSACTIONSONROBOTICS,VOL.31,NO.2,APRIL2015
Fig.4. Forplanning,theeCMPisdesignedtocoincidewiththepointfoot(or Fig.5. PlanningofDCMtrajectoryoverroughterrain.NotethatboththeDCM
footcenter)whichalongwiththeassumptionL˙ =0leadstoaconstantfocus referencetrajectory(boldbluelines)andtheresultingCoMtrajectory(green
point,throughwhichallforcelinespass. curve)are3-D,i.e.,notconstrainedtoahorizontalplane(seealsoFig.15).The
CoM“automatically”followstheDCMfromitsinitialpositionx0 tothefinal
equilibriumpointr vrp,d,N.
Note: in steady state (i.e., x=ξ =r =r +
vrp ecmp
[00Δz ]T), F =[00mg] simply compensates for
vrp ext
gravity. Finally, the VRP encodes the total force (gravity plus To find the desired DCM trajectory from given VRPs, the
externalforces)via method presented in [19] is extended to 3-D. For a constant
mg VRP,thesolutionof(15)is
F = Δz vrp (x−r vrp ). (18) ξ(t)=r +e (cid:17) Δz g vrp t (ξ −r ) (20)
vrp 0 vrp
Fig. 2 displays these results graphically, while Fig. 3 clarifies
whereξ =ξ(0).The“internal”steptimetisresetatthebegin-
thecorrelationsbetweentheeCMP,theCMP,andtheCoPfor 0
ningofeachstep,i.e.,t∈[0,t ](t isthedurationofthe
general(bipedal)robotdynamics. step,i step,i
ith step). With (20) and the constant desired VRPs from (19),
wefindthedesiredDCMlocationsattheendofeachstep(see
III. GENERATIONOFNOMINALDIVERGENTCOMPONENT
Fig.5)viarecursion:
OFMOTIONREFERENCE
(cid:17)
Section II provided all tools that are necessary to design a ξ d,eos,i−1 =ξ d,ini,i = r vrp,d,i + e − Δz g vrp tstep,i
methodto(online)planandtrackadesiredDCMtrajectoryin
×(ξ −r ). (21)
3-D.Forplanning,wefirstmakethefollowingassumptions: d,eos,i vrp,d,i
1) A1:robot’sfeetarepointfeet(correspondingtofootcen-
ξ istheithinitialdesiredDCM.Forplanning,weassume
d,ini,i
tersifrobothasfinite-sizedfeet).
thattheDCMwillcometoastopoverthefinalpreviewedfoot
2) A2:changesinangularmomentumLarezero(L˙ =0). position,i.e.,ξ d,eos,N−1 =r vrp,d,N .Allξ d,eos,i arecomputed
3) A3: instantaneous transitions between left and right SS
via(21).Now,basedon(20),thereferencetrajectoriesforthe
phases[nodoublesupport(DS)].
DCMposition(boldbluelinesinFig.5)canbecomputedas
4) A4:noimpactsduringsupporttransitions. (cid:17)
Note:Theseassumptionsarepurelyusedtofacilitatetheplan- ξ (t)=r +e Δz g vrp (t−tstep,i) (ξ −r ).
d,i vrp,d,i d,eos,i vrp,d,i
ningprocess.Inparticular,theydonotaffectthefeedbackcon-
(22)
trollerorrobustnessanalysisinSectionsVandVI.
The corresponding DCM velocity trajectories are found via
Westartourplanningprocess,byplacingasetofNfootposi-
derivationof(22)
tionsr f,i (wherei∈{1,...,N})ona3-Dground-surface(see (cid:18) (cid:17)
Fig.5).TocomplywiththeassumptionsA1andA2,wechoose ξ˙ (t)= g e Δz g vrp (t−tstep,i) (ξ −r ).
r f,i ,eCMPandCoP(seeFig.4)tobecoincidentforplanning. d,i Δz vrp d,eos,i vrp,d,i
(23)
This way the corresponding forces always pass through both
CoM and planned foot positions r . This leads to a constant That way all future desired DCM trajectories (i.e., for i=
f,i
CoP in case of no perturbations. A desired DCM trajectory 1...N) can be computed. Yet, our feedback controller (see
Section V) only takes the DCM reference of the current step
cannowbederivedasfollows:First,givenadesiredeCMP-to-
VRPheightdifferenceΔz ,wefindthecorrespondingdesired into account. Thus, we evaluate (22) and (23) only for i=1
vrp
(index“1”alwaysindicatesthecurrentstep).
VRPs(seeFig.5)with(11)as
(cid:14) (cid:15) In practice, we limit ourselves to the use of the current
T
r =r + 0 0 Δz . (19) (r ) and next three desired VRPs (r , r ,
vrp,d,i f,i vrp vrp,d,1 vrp,d,2 vrp,d,3
Authorized licensed use limited to: Japan Advanced Institute of Science and Tech. Downloaded on June 06,2026 at 07:40:37 UTC from IEEE Xplore. Restrictions apply.

ENGLSBERGERetal.:THREE-DIMENSIONALBIPEDALWALKINGCONTROLBASEDONDIVERGENTCOMPONENTOFMOTION 359
|     |     |     |     |     |     | Fig.7.    | FullsupportpolygonandTOSP. |                   |          |     |           |                 |        |         |
| --- | --- | --- | --- | --- | --- | --------- | -------------------------- | ----------------- | -------- | --- | --------- | --------------- | ------ | ------- |
|     |     |     |     |     |     | of        | eCMP                       | and corresponding |          |     | external  | forces          | during | DS. For |
|     |     |     |     |     |     | a desired |                            | DCM               | position | and | velocity, | the correlating |        | VRP is  |
obtainedfrom(15)as
(cid:19)
Δz vrp
|     |     |     |     |     |     |      |       |      | r           | =ξ−        |     | ξ˙.  |            | (24) |
| --- | --- | --- | --- | --- | --- | ---- | ----- | ---- | ----------- | ---------- | --- | ---- | ---------- | ---- |
|     |     |     |     |     |     |      |       |      | vrp         |            |     | g    |            |      |
|     |     |     |     |     |     | This | means | that | a reference | trajectory |     | with | continuous | DCM  |
positionandvelocityresultsinacontinuousVRPtrajectoryand
|     |     |     |     |     |     | corresponding |     | continuous |     | eCMP | [see | (11)] | and external | force |
| --- | --- | --- | --- | --- | --- | ------------- | --- | ---------- | --- | ---- | ---- | ----- | ------------ | ----- |
Fig.6. CDS(left)andHT(includingCDS;right)DCMreferencetrajectories. [see (17)] trajectories. This motivates the use of a third-order
Depictedforthreepreviewedfuturefootsteps.
polynomialinterpolationto“round”theedgesofthepreliminary
|     |     |     |     |     |     | DCM    | reference |       | trajectory | (corresponding |             | to  | smooth  | transition |
| --- | --- | --- | --- | --- | --- | ------ | --------- | ----- | ---------- | -------------- | ----------- | --- | ------- | ---------- |
|     |     |     |     |     |     | during | DS).      | Given | a desired  |                | DS duration |     | t , the | idea is to |
and r vrp,d,4 ) to calculate the DCM tracking reference (see DS
Fig. 6 ). This reduces the computational effort while the de- computetwopoints
viation from a trajectory generated with all future VRPs is (cid:17)
|           |                                           |     |     |     |     |     |         |         |     | −   | g        |     |               |      |
| --------- | ----------------------------------------- | --- | --- | --- | --- | --- | ------- | ------- | --- | --- | -------- | --- | ------------- | ---- |
|           |                                           |     |     |     |     |     | ξ       | =r      | +e  | Δz  | ΔtDS,ini | (ξ  | −r            | )    |
| marginal. |                                           |     |     |     |     |     | iniDS,i | vrp,i−1 |     |     | vrp      |     | ini,i vrp,i−1 |      |
| Remark3:  | ThemostsignificantpropertyoftheDCMtrajec- |     |     |     |     |     |         |         |     |     |          |     |               | (25) |
(“iniDS”standsfor“initialdoublesupport”)and
toriesderivedinthissectionisthattheycorrespondtoconstant
(cid:17)
CoPs(e.g.,infootcenters),suchthattheresultingforceprofiles
|     |     |     |     |     |     |     |     |     |     | g   | ΔtDS,end |     | −r  |     |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | -------- | --- | --- | --- |
are likely to be feasible. Since the natural DCM dynamics is ξ =r +e Δz vrp (ξ ) (26)
|     |     |     |     |     |     |     | eoDS,i | vrp,i |     |     |     | ini,i | vrp,i |     |
| --- | --- | --- | --- | --- | --- | --- | ------ | ----- | --- | --- | --- | ----- | ----- | --- |
unstable,itneedstobestabilized(seeSectionV). (“eoDS”standsfor“endofdoublesupport”)onthepreliminary
|     |     |     |     |     |     | DCM | trajectory |     | [see Fig.     | 6 (left)], | where | the   | DCM | would be |
| --- | --- | --- | --- | --- | --- | --- | ---------- | --- | ------------- | ---------- | ----- | ----- | --- | -------- |
|     |     |     |     |     |     | Δt  | =α         |     | t beforeandΔt |            |       | =(1−α |     | )t       |
IV. CONTINUOUSDOUBLESUPPORTANDHEEL-TO-TOE DS,ini DS,ini DS DS,end DS,ini DS
TRAJECTORIES[28] aftertheinstantaneoussupporttransition.Inthisstudy,wechose
|     |     |     |     |     |     | theparameterα |     |        | as0.5.ξ |         |     | andξ   | (andthecorre- |     |
| --- | --- | --- | --- | --- | --- | ------------- | --- | ------ | ------- | ------- | --- | ------ | ------------- | --- |
|     |     |     |     |     |     |               |     | DS,ini |         | iniDS,i |     | eoDS,i |               |     |
A. ContinuousDoubleSupportTrajectories spondingDCMvelocities)areusedasboundaryconditionsfor
The planning method presented in Section III is very pow- theinterpolationpolynomial.
erful, as it allows for the design of walking trajectories over For initial and final DCM position and velocity boundary
conditions,apolynomialparametermatrixcanbefoundas1
| unstructured | (3-D) ground   | surfaces | in real        | time. Yet, | as        | it  |     |      |      |       |     |      |     |     |
| ------------ | -------------- | -------- | -------------- | ---------- | --------- | --- | --- | ---- | ---- | ----- | --- | ---- | --- | --- |
|              |                |          |                |            |           |     |     |      |      |       |     |      | ⎤⎡  | ⎤   |
| primarily    | only considers | single   | support phases | (and       | instanta- |     | ⎡   |      |      |       |     |      |     |     |
|              |                |          |                |            |           |     |     | 2/T3 | 1/T2 | −2/T3 |     | 1/T2 | ξT  |     |
|              |                |          |                |            |           |     |     | s    |      | s     | s   | s    | i n | i   |
n e o u s t r a n s i t i o ns b e t w e en t h e m ) , t h e r e i s th e d ra w b a c k o f a ⎢ ⎥ ⎢ ⎥
|     |     |     |     |     |     |     | ⎢   | −3  | −2  |     |     | −1  | ⎥ ⎢ ξ˙ | ⎥   |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | ------ | --- |
d i s c o n t i n u o u s V R P ( a n d e C M P ) r ef e r e n c e a n d th u s d i sc o n - /T 2 /T 3/ T 2 /T ⎢ T ⎥
|     |     |     |     |     |     | P   | ⎢   | s   |     | s   | s   |     | s ⎥ ⎢ i n | i ⎥ , |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --------- | ----- |
ti n u o u s d e s i r e d e x te r n a l fo r c e s a t t h e s u p p o r t t ra n s i t i o n s ( s e e = ⎢ ⎥ ⎢ ⎥ (27)
|     |     |     |     |     |     |     | ⎣   | 0   | 1   |     | 0   | 0   | ⎦ ⎣ξ T |     |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | ------ | --- |
|     |     |     |     |     |     |     |     |     |     |     |     |     | e n d  | ⎦   |
F inFig.9).Thisleadstodiscontinuitiesinthecommanded
| ext |     |     |     |     |     |     |     |     |     |     |     |     | ξ˙T |     |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
jointtorques,whichcanbeunfeasibleforaphysicalrobotdue 1 0 0 0
end
to its limited actuator dynamics and might excite unmodeled where T denotes the total duration of the transition and
s
structural elasticities. This motivates the derivation of DCM ,ξ˙ ,ξ˙ ]T
|     |     |     |     |     |     | [ξ  | ,ξ  |     | aretheboundaryconditionsontheini- |     |     |     |     |     |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --------------------------------- | --- | --- | --- | --- | --- |
trajectories that lead to continuous eCMP (and correspond- ini ini end end
tialandfinalDCMpositionandvelocity.WithP,foranytime
| ing external | force) transitions. |     | Therefore, | we use a | walking | t∈[0,T |     |     |     |     |     |     |     |     |
| ------------ | ------------------- | --- | ---------- | -------- | ------- | ------ | --- | --- | --- | --- | --- | --- | --- | --- |
s ]theDCMpositionandvelocitycanbecomputedas
state machine (see Section IV-C) and consider the anticipated (cid:20) (cid:21) (cid:20) (cid:21)
|             |                    |     |               |     |           |     |     | ξT(t)  |     | t3  | t2  | t 1 |     |      |
| ----------- | ------------------ | --- | ------------- | --- | --------- | --- | --- | ------ | --- | --- | --- | --- | --- | ---- |
| DS phases   | for the generation |     | of a modified | DCM | reference |     |     |        |     |     |     |     |     |      |
|             |                    |     |               |     |           |     |     |        |     | =   |     |     | P   | (28) |
| trajectory. |                    |     |               |     |           |     |     | ξ˙T(t) |     | 3t2 |     |     |     |      |
|             |                    |     |               |     |           |     |     |        |     |     | 2t  | 1 0 |     |      |
Fig.6(left)showstheoutlineusedforthegenerationofDCM
wheretdenotesthetimeinthecurrentstate(seeSectionIV-C).
| trajectories | with continuous | double | support | (CDS) transitions. |     |     |     |     |     |     |     |     |     |     |
| ------------ | --------------- | ------ | ------- | ------------------ | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
TheCDStrajectorygenerationbuildsonthemethodproposed Thispolynomial interpolation[usingξ iniDS,i ,ξ eoDS,i ,andthe
correspondingDCMvelocitiesasboundaryconditionsin(27)]
inSectionIII,whichleadstoazigzagtrajectory(lightbluelines
| in Fig. 5). | The edges around | the | initial DCMs | ξ   | are now |     |     |     |     |     |     |     |     |     |
| ----------- | ---------------- | --- | ------------ | --- | ------- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
ini,i
“rounded” (turquoise curves in Fig. 6) to guarantee continuity 1Thetransposedenotesarowvector.
Authorized licensed use limited to: Japan Advanced Institute of Science and Tech. Downloaded on June 06,2026 at 07:40:37 UTC from IEEE Xplore.  Restrictions apply.

| 360 |     |     |     |     |     |     | IEEETRANSACTIONSONROBOTICS,VOL.31,NO.2,APRIL2015 |     |     |     |     |     |     |
| --- | --- | --- | --- | --- | --- | --- | ------------------------------------------------ | --- | --- | --- | --- | --- | --- |
Walkingstatemachine:state∈[Stance,IT,SS,DS],statedurations:TIT,TSS,TDS.
Fig.8.
isusedduringDS(turquoisecurvesinFig.6).TheVRP,eCMP, positionscanbecomputedvia
andF canbecomputedvia(24),(11),and(17).
| ext |     |     |     |     |     |     |     |     |     | (cid:17) |     |     |     |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | -------- | --- | --- | --- |
|     |     |     |     |     |     |     |     |     |     | −        | g   |     |     |
DuringSS,exponentialinterpolation(22)isused(lightblue ξ = r +e Δz ΔtDS,ini
|                 |      |                     |     |            |     |     | iniDS,i |     | vrp,T,i−1 |              | vrp |     |      |
| --------------- | ---- | ------------------- | --- | ---------- | --- | --- | ------- | --- | --------- | ------------ | --- | --- | ---- |
| line segments). | Fig. | 6 (left) also shows | the | continuous | VRP |     |         |     |           |              |     |     |      |
|                 |      |                     |     |            |     |     |         | ×(ξ |           | −r vrp,T,i−1 | )   |     | (29) |
trajectories (r vrp (t), pink curves) during DS. During SS, the ini,HT,i
(cid:17)
| V R Pp o s | i ti on s r | a r e c o n st a n t .N | o te tha | t F ig . 6 | s ho w s a t o | p   |     |     |     |     |          |     |     |
| ---------- | ----------- | ----------------------- | -------- | ---------- | -------------- | --- | --- | --- | --- | --- | -------- | --- | --- |
|            | v r p ,i    |                         |          |            |                |     |     |     |     | g   | ΔtDS,end |     |     |
v i ew o f t h e tr a je c t o ri e s . Y e t, j u s t lik e in F ig . 5 , th e r es u lt i n g ξ eoDS,i = r vrp,H,i +e Δz vrp
| DCM,VRP,andeCMPtrajectoriesare3-Dingeneral. |     |     |     |     |     |             |          | ×(ξ     |           | −r      | ).         |     | (30)    |
| ------------------------------------------- | --- | --- | --- | --- | --- | ----------- | -------- | ------- | --------- | ------- | ---------- | --- | ------- |
|                                             |     |     |     |     |     |             |          |         | ini,HT,i  | vrp,H,i |            |     |         |
|                                             |     |     |     |     |     | ξ iniDS,i , | ξ eoDS,i | and the | according | DCM     | velocities | as  | used as |
B. ContinuousHeel-to-ToeTrajectories boundaryconditionsin(27)tocomputethepolynomialparam-
|     |     |     |     |     |     | eters for | the DS | phases. | Unlike | in Section | IV-A, | the SS | DCM |
| --- | --- | --- | --- | --- | --- | --------- | ------ | ------- | ------ | ---------- | ----- | ------ | --- |
Whenawalkingrobotisrestrictedtofullfootsupport(notoe-
off)duringDS,itsmaximumsteplengthandheightislimited. referencetrajectoryisnotcomputedviaexponentialinterpola-
|     |     |     |     |     |     | tion (22) | but again | via | the polynomial |     | interpolation | (28) | with |
| --- | --- | --- | --- | --- | --- | --------- | --------- | --- | -------------- | --- | ------------- | ---- | ---- |
Thisismainlyduetosingularitiesrelatedtothestretchedknee
of the hind leg in the end of DS. To overcome this problem, a ξ eoDS,i−1 as initial and ξ iniDS,i as final boundary condition in
(27),whichresultsinthelightbluecurvesinFig.6(right).The
robotcanuseitstoesorallowtherearfoottotiltarounditsfront
pinkcurvesillustratethecontinuousVRPtransitionsduringSS
edge.This“toe-off”motionleadstoanincreasedeffectivehind
leglengthduringDS.Whilethesingularityproblemiseased,a (fromr vrp,H,i tor vrp,T,i )andDS(fromr vrp,T,i tor vrp,H,i+1 ).
Thefollowingtablegivesanoverviewontheuseoftheinter-
toe-offintroducesanewproblem:Toavoidtiltingoftherobot’s
polationmethodsinthedifferenttrajectorygenerators.
feet,thedesiredCoPhastostayinsidethebaseofsupport.Dur-
ingtoe-off,thesupportpolygonisinstantaneouslydecreasedto
the“toe-offsupportpolygon”(TOSP,seeFig.7).FortheDCM
referencegeneration,weassumetheeCMPtocoincidewiththe Trajectorygenerator DCMinterpolationmethod
CoP(i.e.,notorquesaroundCoMconsidered,seeFigs.3and4). discontinuous exponential(22)
Thus,ifthereferenceeCMPliesoutsidetheTOSP,ithastobe conti.DS doublesupport polynomial(28)
|     |     |     |     |     |     |     |     | singlesupport |     | exponential(22) |     |     |     |
| --- | --- | --- | --- | --- | --- | --- | --- | ------------- | --- | --------------- | --- | --- | --- |
projectedtoit,resultinginadiscontinuouseCMP.Inourmethod
|     |     |     |     |     |     |     | HT  | doublesupport |     | polynomial(28) |     |     |     |
| --- | --- | --- | --- | --- | --- | --- | --- | ------------- | --- | -------------- | --- | --- | --- |
for CDS (see Section IV-A), the eCMP trajectories start from singlesupport polynomial(28)
| thefoot-centers(seer |     |     | inFig.7),suchthatittakes |     |     |     |     |     |     |     |     |     |     |
| -------------------- | --- | --- | ------------------------ | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
eCMP,ini,CDS
comparablylonguntiltheeCMPreachestheTOSP.Inthissec- Remark4: The nominal eCMP computed from the DCM
| tion, we      | propose a heel-to-toe | (HT)            | shift of      | the eCMP | during   |            |             |           |          |         |                   |               |        |
| ------------- | --------------------- | --------------- | ------------- | -------- | -------- | ---------- | ----------- | --------- | -------- | ------- | ----------------- | ------------- | ------ |
|               |                       |                 |               |          |          | references | in Sections |           | IV-A and | IV-B    | is not guaranteed |               | to lie |
| SS to achieve | an earlier            | entry of the    | corresponding |          | eCMP     | in         |             |           |          |         |                   |               |        |
|               |                       |                 |               |          |          | within the | (BoS).      | A nominal | eCMP     | outside | the               | BoS increases |        |
| the TOSP      | so that the           | robot can start | its toe-off   | motion   | earlier. |            |             |           |          |         |                   |               |        |
thelikelihoodofinfeasibledesiredforcesandthustheneedfor
Therefore,weconsidertwoeCMPs—oneclosetotheheeland
feasibleforcemapping(seeSectionVII).
oneclosetothetoe—insteadofonlyonecentraleCMPforeach
foot.Asbefore,thecorrespondingheel-andtoe-VRPs(r
|         |        |                                   |     |     | vrp,H,i | C. WalkingStateMachine |     |     |     |     |     |     |     |
| ------- | ------ | --------------------------------- | --- | --- | ------- | ---------------------- | --- | --- | --- | --- | --- | --- | --- |
| andr    | )areΔz | abovetheheel-andtoe-eCMPs.Instead |     |     |         |                        |     |     |     |     |     |     |     |
| vrp,T,i | vrp    |                                   |     |     |         |                        |     |     |     |     |     |     |     |
ofonecentralVRPineachfoot,wenowusebothheel-andtoe- Weuseawalkingstatemachine(seeFig.8)tokeeptrackof
VRPsineachfoottofirstderivethepreliminaryDCMtrajectory andthoroughlyswitchbetweenwalkingstatesandprovidethe
[darkbluelinesinFig.6(right)],assuminginstantaneoustran- DCMinterpolatorswiththenecessaryinputs(suchaspreviewed
sitions. As in Section III, this is done via backward recursion foot positions and the current time in statet).In total, we dis-
(21), starting with the final previewed toe-VRP and iterating tinguishfourstates:stance,initialtransfer(IT),SS,DS.Stance
backwardintimeoverallheel-andtoe-VRPsuntilthecurrent canbeseenastherobotidlestate,wherenowalkingtrajectories
one. That way, all future initial HT DCMs ξ and initial arecommandedanditissimplybalancinginplace.DuringIT,
ini,HT,i
toe-to-heelDCMsξ ini,TH,i arecomputed.Themaindifference therobotshiftsitsDCMfrombetweenitsstancefeettothefinal
is that in (21) instead of t we use Δt =α t (HT DS DCM position ξ of the upcoming step (see Fig. 6).
|     |     | step,i | HT  |     | HT step,i |     |     | eoDS,2 |     |     |     |     |     |
| --- | --- | ------ | --- | --- | --------- | --- | --- | ------ | --- | --- | --- | --- | --- |
transition)andΔt =(1−α )t (toe-to-heeltransition) SSandDSstatecorrelatewiththephasesdescribedinSection
|     | TH  | HT  | step,i |     |     |     |     |     |     |     |     |     |     |
| --- | --- | --- | ------ | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
asthedurationoftransition.Inthisstudy,wechosetheparam- IV.Atimerassociatedwiththewalkingstatemachineprovides
eterα as0.5.TheedgesaroundtheinitialHT-DCMsarenow theexponentialandpolynomialinterpolators(22)and(28)with
HT
rounded via third-order polynomial splines [turquoise curves the time in state t. It increases t, until the duration of the cur-
|     |     |     |     |     |     |     |     | (t∈[0,T |     |     | ∈{T |     | }), |
| --- | --- | --- | --- | --- | --- | --- | --- | ------- | --- | --- | --- | --- | --- |
in Fig. 6 (right)] to achieve a continuous VRP transition from rent state is reached ], where T ,T ,T
|     |     |     |     |     |     |     |     |     | s   |     | s   | IT SS | DS  |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | ----- | --- |
toetoheelduringDS.Therefore,theinitialandfinalDSDCM whichtriggersastatetransitionandresetst(t=0).Aftereach
Authorized licensed use limited to: Japan Advanced Institute of Science and Tech. Downloaded on June 06,2026 at 07:40:37 UTC from IEEE Xplore.  Restrictions apply.

ENGLSBERGERetal.:THREE-DIMENSIONALBIPEDALWALKINGCONTROLBASEDONDIVERGENTCOMPONENTOFMOTION 361
Fig.9. Comparisonofdiscontinuous(reddashed),CDS(greendash-dotted)andHT(bluesolid)trajectorygenerators.Showntrajectoriescorrespondtoawalk
withthefollowingparameters:tstep=0.8s,tDS=0.2s,steplength0.5m,stepwidth0.2m,footlength0.15m.
DSphase,thestatemachinecheckswhethertherearemoresteps
totakeandthendecidestoswitchtostanceorthenextSSphase.
AsmentionedinSectionIII,inourimplementation,wedis-
tinguishbetweenthelistofpreplannedfootsteps(e.g.,100pre-
| planned | footsteps | for walking |     | from one | room to | another) | and |     |     |     |     |
| ------- | --------- | ----------- | --- | -------- | ------- | -------- | --- | --- | --- | --- | --- |
thelistofpreviewedsteps.Thelattercontainsonlyanumberof
steps(typicallyfour,asinFig.6),whichareconsideredforthe
| DCM reference |           | trajectory. | In the      | beginning | of each       | SS  | phase, |     |     |     |     |
| ------------- | --------- | ----------- | ----------- | --------- | ------------- | --- | ------ | --- | --- | --- | --- |
| the list of   | previewed | steps       | is updated, | and       | all reference |     | points |     |     |     |     |
(seeSectionIV)forthecurrentSSandupcomingDSarecom-
puted.Inaddition,thepolynomialparametermatrixfrom(27)
| is precomputed. |       | For advanced |     | applications | (e.g.,        | online  | foot- |                                                                |     |     |     |
| --------------- | ----- | ------------ | --- | ------------ | ------------- | ------- | ----- | -------------------------------------------------------------- | --- | --- | --- |
| adjustment),    | these | computations |     | might        | be done every | control |       |                                                                |     |     |     |
|                 |       |              |     |              |               |         |       | Fig.10. Comparison(topview)ofVRP(pink),DCM(blue),andCoM(green) |     |     |     |
cycle,otherwiseaonce-per-stepprecomputationissufficient. referencetrajectories.Top:discontinuous[22],middle:CDS(SectionIV-A),
bottom:HT(SectionIV-B)trajectories.
D. ResultingDivergentComponentofMotion
ReferenceTrajectories
decreasetheriskoflossofcontrol.Onecanalsoobservelower
Fig.9showsacomparisonofthediscontinuous,CDS,andHT maximum CoM velocities for the CDS and HT trajectories,
trajectory generators for a four-step sample walk of a bipedal which correlates with lower required joint speeds or higher
robot (find details of the walking task in the caption). For the maximumwalkingspeedforgivenmaximumjointvelocities.
|         |                  |     |           |          |                |     |     | The table below | shows a quantitative | comparison | of the |
| ------- | ---------------- | --- | --------- | -------- | -------------- | --- | --- | --------------- | -------------------- | ---------- | ------ |
| CDS and | HT trajectories, |     | the force | profiles | are continuous |     | (as |                 |                      |            |        |
compared with discontinuous force profiles for the original achievedsagittalforces,DCMvelocities,andCoMvelocities.
| method | from Section |     | III) and | the maximum | absolute |     | of the |     |     |     |     |
| ------ | ------------ | --- | -------- | ----------- | -------- | --- | ------ | --- | --- | --- | --- |
externalforcesisstronglydecreased,resultinginsmallermini-
ξ˙
mumrequiredjointtorques. Algorithm Fext,x,max[N] x,max[m ] x˙com,max[m ]
|     |     |     |     |     |     |     |     |     |     | s   | s   |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
ThemaximumDCMvelocity(especiallyinsagittaldirection abs. perc. abs. perc. abs. perc.
| x) is drastically |     | reduced | (see | quantitative | comparison |     | in the |     |     |     |     |
| ----------------- | --- | ------- | ---- | ------------ | ---------- | --- | ------ | --- | --- | --- | --- |
tablebelow).Astheterm“DCM”indicates,theDCMvelocity discont.DS 190 100% 1.86 100% 0.98 100%
|     |     |     |     |     |     |     |     | cont.DS | 136 71.6% 1.31 | 70.4% 0.85 | 86.7% |
| --- | --- | --- | --- | --- | --- | --- | --- | ------- | -------------- | ---------- | ----- |
isameasureforhowfastoneoftherobotstates(theDCM)is cont.DS/HT 90.2 47.5% 1.01 54.3% 0.76 77.6%
| diverging. | Although       | we  | make | use of this  | divergence    | to  | allow |     |     |     |     |
| ---------- | -------------- | --- | ---- | ------------ | ------------- | --- | ----- | --- | --- | --- | --- |
| the robot  | to dynamically |     | walk | (“controlled | divergence”), |     | it    |     |     |     |     |
comes with the inherent danger of loss of control if the actual Fig. 10 shows a top view for the three different DCM tra-
interactions of the robot system with its environment differ jectory generators (discontinuous, CDS, and HT). Once again
from the predicted ones. For instance in case of a delayed notethediscontinuousandcontinuoustrajectoriesoftheVRPs
landing of the swing foot, the DCM during SS may overshoot (pink).Inaddition,notethattheDCMfinallycomestoastopat
out of the previewed (DS) support polygon, which may result thecenterofthesupportingfeet.Thus,therecursionfromSec-
in unrecoverable instability of the robot. Thus, the lower tion III starts from ξ d,eos,N−1 =(r vrp,d,N−1 +r )/2,
vrp,d,N
DCM velocities observed for the CDS and HT trajectories whenlessthanfourstepsarepreviewed.
Authorized licensed use limited to: Japan Advanced Institute of Science and Tech. Downloaded on June 06,2026 at 07:40:37 UTC from IEEE Xplore.  Restrictions apply.

362 IEEETRANSACTIONSONROBOTICS,VOL.31,NO.2,APRIL2015
V. THREE-DIMENSIONALDIVERGENTCOMPONENT VI. ANALYSISOFROBUSTNESSOFDIVERGENTCOMPONENT
OFMOTIONTRACKINGCONTROL OFMOTIONCONTROL
TotrackthedesiredDCMtrajectory,weaimataclosed-loop InSectionV,weintroducedanominallyasymptoticallystable
dynamicsoftheform DCMtrackingcontroller.Inthefollowingsections,weexamine
itsrobustnesswithrespectto:
ξ˙−ξ˙ =−k (ξ−ξ ) (31)
(cid:8) (cid:9)(cid:10) d(cid:11) ξ(cid:8) (cid:9)(cid:10) d(cid:11) 1) CoMerror,
e˙ξ eξ 2) constantexternalperturbation(force),
3) unknownforcelag,
whichisstablefork >0(DCMerrore convergesasymptoti-
ξ ξ
4) errorintotalmassestimation.
cally).AstheDCMerrore convergesasymptotically,alsothe
ξ
Bycombining(18)and(32),thetotalcommandedforceacting
commandedVRPr anditscorrespondingeCMPr con-
vrp ecmp
ontheCoMcanbeexpressedas
vergetotheirdesiredvalues.Thisdesireddynamicsisrealized
exactlybyaDCMtrackingcontrollawoftheform mˆ
(cid:19) (cid:19) F = (xˆ − ξˆ −k b(ξˆ−ξ )+bξ˙ ) (36)
c b2 ξ d d
Δz Δz
r =ξ+k vrp (ξ−ξ )− vrp ξ˙ . (32)
vrp ξ g d g d where mˆ, xˆ, and ξˆdenote the estimated mass, CoM position,
andDCMposition,respective(cid:16)ly.Notethatthroughoutthissec-
Notethat(32)onlystabilizestheunstableDCMdynamics,with-
tion,wesubstitutedtheterm Δz /g byb(asinthederiva-
vrp
out influencing the naturally stable CoM dynamics (16). The
tions) to keep the equations clear and compact. Equation (36)
closed-loopdynamicshastheform
returns the desired (total, i.e., sum of gravitational and exter-
(cid:20) (cid:21) (cid:20) (cid:17) (cid:17) (cid:21)(cid:20) (cid:21)
x˙ − g I g I x nal) force F c (“c” stands for “control”), which ideally results
= Δzvrp Δzvrp inthedesiredtrackingbehavioroftheDCM.Thecommanded
ξ˙ (cid:8) 0 (cid:9)(cid:10) −k ξ I ξ (cid:11) external force can be found as F ext,c =F c −F g . In the fol-
lowing, we will assume mˆ =m, xˆ=x, and ξˆ=ξ (perfect
feedback
(cid:20) (cid:21)(cid:20) (cid:21)
model/measurements),ifnotstateddifferently.
0 0 ξ
+ d . (33) Guaranteeing system stability is the most important goal of
(cid:8) k ξ I (cid:9) I (cid:10) ξ˙ d (cid:11) a controller. Yet, for some underactuated systems, such as a
bipedal walker, it can be disadvantageous to have imaginary
feedforward
parts of the system eigenvalues and thus overshooting behav-
Here, I and 0 denote 3 × 3 unit and zero matrices. Since
ior of the controller. Therefore, we will—where needed—also
theeigenvaluesofthesystemmatrixarestablefork >0and
ξ examinethisissueandprovidedesignrules.
the feedforward terms ξ d and ξ˙ d are bounded (see Fig. 9), 1) Robustness w.r.t. CoM Error: Here, we examine the in-
the preconditions for BIBO stability are fulfilled. The system fluence of an error in the CoM estimate on the stability of the
matrixistime-invariant,whichisanadvantagecomparedwith proposedDCMcontroller(36).Suchanerrorcanoccur,when
[19]. This stability analysis neglects physical limitations such therobotmodelisinaccurateorwhentherobotiscarryingaload
aslimitedbaseofsupport(seeSectionVII). ofunknownmassproperties.ThemeasuredCoMpositionis
With(32)and(17),wefindthedesiredexternalforceas
mg (cid:14) (cid:15) xˆ=x+Δx (37)
F = (x−(r − 0 0 Δz T )). (34)
ext,d Δz (cid:8)vrp (cid:9)(cid:10) vrp (cid:11)
vrp where Δx denotes the CoM error. As the CoM position error
recmp,c
Δxmaynotbeconstant,theestimatedCoMvelocitybecomes
Note that the only equations that are finally needed are (21)– xˆ˙ =x˙ +Δx˙.UsingthedefinitionoftheDCM(3),wefindthe
(23)(orthecorrespondingequationsfromSectionIV)for3-D followingcorrelationbetweentheestimatedandrealDCM:
DCM trajectory generation and (32) and (34) for force-based
DCM tracking control. They can be computed in real time on ξˆ=ξ+Δx+bΔx˙. (38)
any computer. The main design parameters are “average CoM
Inserting (37) and (38) into the control law (36) and setting
height”Δz ,DCMtrackinggaink andtimeperstept .
vrp ξ step F =F in(5)resultsinthefollowingclosed-loopdynamics:
Remark5: Forconstantdesir(cid:17)edVRPs,thedesiredDCMve- c
(cid:20) (cid:21) (cid:20) (cid:21)(cid:20) (cid:21) (cid:20) (cid:21)(cid:20) (cid:21)
locitywith(15)becomesξ˙ d = Δz g vrp (ξ d −r vrp,d,1 ).Using x˙ = −1 b I 1 b I x + 0 0 ξ d
this,theDCMtrackingcontrollaw(32)becomes ξ˙ 0 −k I ξ k I I ξ˙
(cid:19) ξ ξ d
(cid:20) (cid:21)(cid:20) (cid:21)
r =r +(1+k Δz vrp)(ξ−ξ ). (35) 0 0 Δx
vrp vrp,d,1 ξ g (cid:8) (cid:9)(cid:10) d(cid:11) + . (39)
−k I −(k b+1)I Δx˙
eξ ξ ξ
ThisshowsthatthecommandedVRPdeviatesfromthenominal Thedynamicsmatrixisunchangedcomparedwith(33).Thus,
VRPr incaseofperturbations.Equation(35)willbeused forboundedCoMerrorsΔxandΔx˙ andDCMreferencesξ
vrp,d,1 d
inthemethodforstepadjustment(seeFig.13). andξ˙ ,thepreconditionsforBIBOstabilityarefulfilled.
d
Authorized licensed use limited to: Japan Advanced Institute of Science and Tech. Downloaded on June 06,2026 at 07:40:37 UTC from IEEE Xplore. Restrictions apply.

ENGLSBERGERetal.:THREE-DIMENSIONALBIPEDALWALKINGCONTROLBASEDONDIVERGENTCOMPONENTOFMOTION 363
Fig.11. Leftandmid:Typicalcourseofeigenvalues(real/imaginaryparts),Verticallinesdenotecriticalvaluesofkf.right:Criticalvaluesforkf,asafunction
oftheDCMgainkξ.Plottedforb=0.2856s(correspondstoΔzvrp =0.8m).
IfaconstantCoMoffsetΔxisassumed,thedynamicsofthe controllaw(36),wefindthefollowingclosed-loopdynamics:
DCMerrore =ξ−ξ hasthefollowingsolution
ξ d ⎡ ⎤ ⎡ ⎤⎡ ⎤
e ξ (t)=−Δx + (cid:8)e − → (cid:9) k (cid:10) 0 ξ(cid:11) t (e ξ,0 +Δx) (40) ⎢ ⎢ ⎣ x ξ ˙ ˙ ⎥ ⎥ ⎦= ⎢ ⎢ ⎣ − − 1 1 b b I I 1 1 b b I I m b 0 I ⎥ ⎥ ⎦ ⎢ ⎣ x ξ ⎥ ⎦
wheree denotestheinitialDCMerror.Then,e tendstoward F˙ mkf I −mkf (1+kξ b) I −k I F
ξ,0 ξ b2 b2 f
astationaryerrore =−Δxfort→∞. ⎡ ⎤
ξ,stat 0 0 (cid:20) (cid:21)
2)Robustnessw.r.t.UnknownExternalPerturbation:Inthis ⎢ ⎥ ξ
⎢ ⎥ d
section,weexaminetheeffectofanunknownconstantexternal +⎣ 0 0 ⎦ . (45)
force ΔF onto the closed-loop dynamics. The total force F, mkξ kf I mkf I
ξ˙
d
actingontherobot’sCoM,iscomposedofthecontrolforceF c b b
andtheexternalperturbation:
We provide analytic expressions for two critical values of k .
f
F =F c +ΔF. (41) Thefirstone,k f,crit,stab ,isthelimitforasymptoticstabilityofthe
system (all eigenvalues stable for k >k ). The second
f f,crit,stab
With(4),(5),(41),and(36),theclosed-loopdynamicsbecomes
one,k ,isalimitwhichassuresalleigenvaluesarereal
(cid:20) (cid:21) (cid:20) (cid:21)(cid:20) (cid:21) f,crit,imag
x˙ −1 I 1 I x fork f >k f,crit,imag .
= b b Fig. 11 (left and mid) shows the typical variation of the
ξ˙ 0 −k I ξ
ξ threeeigenvaluesfordifferentforce-dynamicsconstantk .One
(cid:20) (cid:21)(cid:20) (cid:21) (cid:20) (cid:21) f
eigenvalueisstablefork >0,whiletheothertwoareunstable
0 0 ξ 0 f
d
+ + ΔF. (42) fork f <k f,crit,stab .Wefindk f,crit,stab as
k I I ξ˙ b I
ξ d m
k
Thedynamicsmatrixisunchangedcomparedwith(33);there- k = ξ . (46)
fore, the eigenvalues are stable for k ξ >0 and b>0. The dy- f,crit,stab 1+k ξ b
namicsoftheDCMerrore =ξ−ξ hasthesolution
ξ d
(cid:12) (cid:13) Fig.11(right)correlatesk withk .
f,crit,stab ξ
e ξ (t)= b m Δ k F ξ + (cid:8)e − → (cid:9) k (cid:10) 0 ξ(cid:11) t e ξ,0 − b m Δ k F ξ (43) k ξ R → em ∞ ar ; k th 6 e : re k f f o , r c e ri , t,s f t o ab r e c v o e n r v y er c g h e o s ic t e o o a f n k u ξ p t p h e e r s l y i s m te it m o i f s 1 g b u f a o r- r
anteed to be stable if k > 1. Otherwise, it has to be assured
f b
e ξ,0 istheinitialDCMerror.e ξ tendstowardastationaryerror that k <k = kf . Thus, for each k >0 a small
e
ξ,stat
=bΔF/(mk
ξ
) for t→∞. Then, the effect of (36) is
enoug
ξ
hDCM
ξ,m
g
a
a
x,
i
s
n
ta
k
ble
can
1
b
−
e
kf
fo
b
undsuchthatthesy
f
stemisstable.
equivalenttoalinearspringofstiffnessc = mkξ. ξ
ξ b HigherDCMgainsleadtoinstability.
3)Robustnessw.r.t.UnknownForceLag:Inrealworldrobotic
Remark7: Incasealleigenvaluesofsystem(45)arestable,
systems,thecommandedforcecanoftennotbecreatedinstan-
thereisnosteady-stateerror(i.e.,x=ξ =ξ ).
d
taneously, but is subject to a lag. To examine this effect, we
We will now present the second critical value for k , such
f
modeltheforcedynamicsas
that for k >k all eigenvalues are real. For fast force
f f,crit,imag
F˙ =−k (F −F ) (44) dynamics(highk f ),threerealeigenvaluesexist.Belowacritical
f c
value (k <k ), only one real eigenvalue exists. For
f f,crit,imag
where F and F denote the real and commanded forces, and the limit case k =k the system has one single and
c f f,crit,imag
k >0.Combining (16),(5),and(44)andapplyingtheDCM onedoublerealeigenvalue[seealsoFig.11(left)].Withsome
f
Authorized licensed use limited to: Japan Advanced Institute of Science and Tech. Downloaded on June 06,2026 at 07:40:37 UTC from IEEE Xplore. Restrictions apply.

364 IEEETRANSACTIONSONROBOTICS,VOL.31,NO.2,APRIL2015
In order for λ to have imaginary parts (see Fig. 12), the
1,2
radicandof(51)hastobenegative,whichisfulfilledby
(cid:12) (cid:13)
1−k b 2
d <d =− ξ . (52)
m m,krit,imag 1+k b
ξ
Equation (52) has a maximum of d =0 for k = 1,
m,krit,imag ξ b
i.e.,forthischoiceofk ,theeigenvalueshaveimaginaryparts
ξ
evenforaslightlyunderestimatedmass.
VII. FORCEMAPPINGANDFEASIBILITYASSURANCE
Thissectionismeanttoprovideanoutlineofhowthedesired
external force from (34) can be mapped to feasible command
Fig.12. Influenceofmassestimateerroroneigenvalues(realversusimag.).
outputs. In the unperturbed case, our control framework pro-
ducesdesiredexternalforceswhichintersectwiththenominal
algebraicanalysis,wefindthecriticalvalueas eCMP and the CoM at all times so that they comply with the
contactconstraintsverywell.Yet,incaseofperturbations,the
2−3d−3d2 +2d3 +2w desiredforcesforDCMtrackingarenotguaranteed tobefea-
k = (47)
f,crit,imag b(1−d)2 sible. This poses the challenge of finding the optimal control
outputs, which best fulfill the desired tasks (e.g. contact force
whered=k ξ bandwstandsfor control) while being feasible. One option for finding optimal
(cid:16) control outputs is quadratic programming (QP) [29], [30]. In
w = 1−3d+6d2 −7d3 +6d4 −3d5 +d6. (48) the following, one possible QP formulation for mapping de-
siredforcestofeasiblecontroloutputsisoutlined:2
InFig.11(right),k isplottedoverk .
f,crit,imag ξ
Remark8: Theanalysispresentedinthissectionmayalsobe
q¨
m
,τ
in
,ρ
. (cid:5)ΔF ext (cid:5)2 WF +(cid:5)Δr(q¨,τ,ρ)(cid:5)2 Wr
ofinterestwhendesigninga(firstorder)filterforthecontroller
implementation,whichmightbebeneficialinreal-worldcontrol s.t. Mq¨+n=STτ +J c TW c (eq.ofmotion)
applications suffering from severe noise. The critical values J q¨+J˙ q˙ =0 (contactconstraint)
(cid:8)c (cid:9)(cid:10) c (cid:11)
k and k can be used to estimate how much
f,crit,stab f,crit,imag
filteringisallowedwithoutproducingthementionedundesirable x¨c
effects(instabilityandoscillations). W =Qρ
c
4)Robustnessw.r.t.ErrorinMassEstimate:Inthissection,
τ ≤τ ≤τ
we examine how an inaccurate estimation of the robot’s mass
affectsthestabilityoftheDCMcontroller(36).Foramasserror 0≤ρ≤ρ. (53)
Δm=d m,theestimatedmassis
m
The base link and joint accelerations q¨, the joint torques τ,
mˆ =m+Δm=(1+d )m. (49) and the contact force magnitudes ρ are used as optimization
m
variables. As in [30], the friction cones in the robot’s feet are
Combining(16)and(5)andusing(49)intheDCMcontrollaw approximated by base vectors, such that the contact wrenches
(36),wefindthefollowingclosed-loopdynamics: W c canbecomputedfromρviatheadjointQ.Equation(53)
(cid:20) (cid:21) (cid:20) (cid:21)(cid:20) (cid:21) minimizes the norm of the force error ΔF ext and all other
x˙ −1 I 1 I x taskerrorsΔr(q¨,τ,ρ)(tasksmayinclude,e.g.,desiredspatial
b b
=
ξ˙ dm I (−k −(k + 1)d )I ξ accelerationsofthefeetanddesiredbodyposture),whilefeasi-
(cid:20) b ξ ξ b m (cid:21)(cid:20) (cid:21) bilityisassured.ThediagonalmatricesW F andW r allowto
0 0 ξ weightthedifferenttasks.TheexternalforceerrorΔF can
d ext
+ . (50) becomputedas
(1+d )k I (1+d )I ξ˙
m ξ m d
ΔF =AW −F . (54)
ext (cid:8) (cid:9)(cid:10) c(cid:11) ext,d
Thecorrespondingeigenvaluesare
(cid:17)
Fext
1
λ =− (a± a2 −4k b(1+d ) (51) Here, A denotes the adjoint mapping of the contact wrenches
1,2 2b ξ m W to the external force F acting on the CoM. F is
c ext ext,d
the desired external force, provided by (34). The first equality
wherea=(1+d )(1+k b).Simpleanalysisshowsthatthe
m ξ
eigenvalues can only become positive if k <0 or d <−1 constraint in (53) denotes the robot’s equation of motion. M
ξ m
(total estimated mass smaller than zero) holds. For a positive
DCMgainandanyestimationofapositivemass(self-evident),
2IHMCusesasimilarapproachtocontrolAtlas[29](seeSectionVIII-B).
thesystemisguaranteedtobestable. QP-basedwholebodycontrolforTORO[31]ispartofourongoingresearch.
Authorized licensed use limited to: Japan Advanced Institute of Science and Tech. Downloaded on June 06,2026 at 07:40:37 UTC from IEEE Xplore. Restrictions apply.

ENGLSBERGERetal.:THREE-DIMENSIONALBIPEDALWALKINGCONTROLBASEDONDIVERGENTCOMPONENTOFMOTION 365
|     |     |     |     |     | Fig. | 14. Prismatic | inverted | pendulum | simulation. |     | Top: desired (black) | and |
| --- | --- | --- | --- | --- | ---- | ------------- | -------- | -------- | ----------- | --- | -------------------- | --- |
realDCMs,Bottom:desired(pointfootposition,black)andrealeCMPs.
Fig.13. Appropriatestepadjustmenton3-Dgroundsurface.
|     |     |     |     |     | eCMPs | “above” |     | the CoM | are projected |     | onto the CoM | itself, |
| --- | --- | --- | --- | --- | ----- | ------- | --- | ------- | ------------- | --- | ------------ | ------- |
resultinginzeroexternalforce(i.e.,free-fallingrobot).
denotes the inertia matrix, the vector n encodes Corioli, cen- Tocompensateforthelackofcontrollability,therobotadjusts
trifugalandgravitationaltorques,Sistheactuationmatrix,and itstargetlocationforthesubsequentstep.Duetothenonlinear-
| J isthecontact | Jacobian. | Thesecond | equality | constrainten- |     |     |     |     |     |     |     |     |
| -------------- | --------- | --------- | -------- | ------------- | --- | --- | --- | --- | --- | --- | --- | --- |
c ity of (55), the current state is numerically integrated forward
=0.Theoperators•and•
forcesthecontactconstraint,i.e.,x¨ to provide estimates for the initial DCM ξ and CoM
|     |     | c   |     |     |     |     |     |     |     |     | ini,2,est |     |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --------- | --- |
intheinequalityconstraintsdenotelowerandupperlimits.The
x ini,2,est atthesteptransition.Reordering(21),wecomputethe
|     |     |     |     |     |     |     | r∗  |     |     |     | r∗  |     |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
contact force magnitudes ρ are constraint to be positive, such ideal VRP (and the corresponding eCMP ),
|     |     |     |     |     |     |     | vrp,2,d |     |     |     | ecmp,2,d |     |
| --- | --- | --- | --- | --- | --- | --- | ------- | --- | --- | --- | -------- | --- |
thattheunilateralityconstraintisensured.Theresultingoptimal which would shift the DCM from the estimated initial DCM
| jointaccelerationsq¨ | ∗ ortorquesτ∗ |     | maybecommandedtothe |     |           |                       |     |     |     |                     |     |     |
| -------------------- | ------------- | --- | ------------------- | --- | --------- | --------------------- | --- | --- | --- | ------------------- | --- | --- |
|                      |               |     |                     |     | ξ         | tothefinaldesiredDCMξ |     |     |     | ofthatstepwithinthe |     |     |
|                      |               |     |                     |     | ini,2,est |                       |     |     |     | eos,2,d             |     |     |
robot.Note:duetotheinequalityconstraints,globalstability,as next stepping time (dashed blue line in Fig. 13). The intersec-
shownfortheunderlyingcontrollaw(32),cannotbeguaranteed -to-r∗
|     |     |     |     |     | tionr | ecmp,2,a | ofthelinex |     | ini,2,est |     | withtheground |     |
| --- | --- | --- | --- | --- | ----- | -------- | ---------- | --- | --------- | --- | ------------- | --- |
ecmp,2,d
forunderactuatedrobots. is chosen as target location for the adjusted step. It is used as
|     |     |     |     |     | currentfootlocationr |     |     |     | (seeSectionIII)atthesupporttransi- |     |     |     |
| --- | --- | --- | --- | --- | -------------------- | --- | --- | --- | ---------------------------------- | --- | --- | --- |
f,1
VIII. SIMULATIONSANDEXPERIMENTS tion (see step updater block in Fig. 16). The adjusted nominal
|     |     |     |     |     | VRP | r       | is found | Δz  | further | above. | With r  | and |
| --- | --- | --- | --- | --- | --- | ------- | -------- | --- | ------- | ------ | ------- | --- |
|     |     |     |     |     |     | vrp,2,a |          |     | vrp     |        | vrp,2,a |     |
A. PrismaticInvertedPendulumSimulations(PointMass) ξ ,thedesiredinitialDCMξ iscomputedvia(21).
|     |     |     |     |     | eos,2,d |     |     |     |     | ini,2,d |     |     |
| --- | --- | --- | --- | --- | ------- | --- | --- | --- | --- | ------- | --- | --- |
Todemonstratetheperformanceofthemethodsproposedin Now,theadjustedDCMreference(solidbluelineinFig.13)is
computedvia(22)and(23).
SectionsIIIandV,wecarriedoutsimulationsbasedonthePris-
maticInvertedPendulummodel[23](robotismodeledaspoint This step adjustment has two beneficial properties: 1)
|     |     |     |     |     | Since | the | initial | commanded | eCMP | r   | [computed |     |
| --- | --- | --- | --- | --- | ----- | --- | ------- | --------- | ---- | --- | --------- | --- |
mass with two massless point feet). We assume instantaneous ecmp,c,ini
|     |     |     |     |     | from | the | initial | DCM | error Δξ |     | via (35) and | (11)] |
| --- | --- | --- | --- | --- | ---- | --- | ------- | --- | -------- | --- | ------------ | ----- |
impact-free transitions between SS phases (no DS). Fig. 15 ini,2
showsascreenshotofthesimulation.First,wepreplandesired is perfectly in the actuated direction (line CoM-to-foot),
|                  |            |            |         |                 | good | convergence |     | in the | beginning | of  | the subsequent | step |
| ---------------- | ---------- | ---------- | ------- | --------------- | ---- | ----------- | --- | ------ | --------- | --- | -------------- | ---- |
| footprints (also | applicable | for online | planned | foot locations) |      |             |     |        |           |     |                |      |
ona3-Dgroundsurfaceofknowngeometry.Themethodsfor is assured. 2) If the DCM error converges to zero, the
planningandreal-timecontrolareexactlytheonesdescribedin commanded eCMP becomes consistent with the point-foot
constraint.
SectionsIIIandV.Duetothemodelassumptions(pointmass
andpointfoot),onlythedirectionCoM-to-footisfeasibleforthe InthesimulationshowninFigs.14and15,thesteppingtime
wassetto0.5s.Themodeledmasswas60kg.Theapproximate
externalforces,whiletheothertwospatialdirectionsareunac-
tuated(robotfollowsitsunstablenaturaldynamics).Therefore, “averageheight”oftheCoMoverthegroundwassettoΔz vrp =
thedesiredeCMPr hastobeprojectedvia 0.8m.Thesurfaceheightvariedbetweenplus50cmandminus
ecmp,c
|     |     |     |     |     | 10  | cm. An | unknown | lateral | disturbance |     | of 58.86 N | (10% of |
| --- | --- | --- | --- | --- | --- | ------ | ------- | ------- | ----------- | --- | ---------- | ------- |
r =x+u uT (r −x) (55) robot’s weight)—active from t=2.25s till t=6.75s—was
|     | ecmp,f | x,f x,f | ecmp,c |     |     |     |     |     |     |     |     |     |
| --- | ------ | ------- | ------ | --- | --- | --- | --- | --- | --- | --- | --- | --- |
perturbingtherobot.Additionally,att=2.75sandt=3.75s,
where r ecmp,f is the best feasible eCMP and u x,f is the unit therobotsufferedlateralandverticalpushes,eachresultingin
vectorpointingfromtheCoMtothepointfoot.Tocomplywith asuddenvelocitychangeof1m/s.Therobotwaswellableto
theconstraintthatthefeetcanonlypushtheCoMoff,desired compensate for the perturbations. After the perturbations, the
Authorized licensed use limited to: Japan Advanced Institute of Science and Tech. Downloaded on June 06,2026 at 07:40:37 UTC from IEEE Xplore.  Restrictions apply.

366 IEEETRANSACTIONSONROBOTICS,VOL.31,NO.2,APRIL2015
Fig.15. Simulationofaprismaticinvertedpendulum[23].Walkingdirection:lefttoright.Thebipedismodeledaspointmasswithtwopointfeet.Theredlines
denotealateraldisturbancecorrespondingto10%oftherobot’sweight.Thepinklinesdenoteahorizontalandaverticalpush,eachcorrespondingtoasudden
velocitychangeof1m/s.Theblackpointsonthegrounddenotethepreplannedfootsteplocations.
Fig.16. Overallcontrolframework(stepadjustmentisonlyimplementedforprismaticinvertedpendulumsimulation).
desiredfootlocationsweretrackedverywellafteracoupleof Atlasrobotaccomplishedtogetfullmarksfortheterraintask,
steps.Notethatinthissimulationneitherafinite-sizedfootnor which was composed of ramps, stairs, and inclined stairs [see
torquesaroundtheCoMwereavailable,showingtherobustness Fig. 19 (right)]. Fig. 20 shows an experimental result of Atlas
oftheproposedcontrollawsandstepadjustmentmethod. walkingonflatgroundwhileusingtheCDStrajectorygenerator
Other simulation setups including (unknown) constant and (fromSectionIV-A).Theplotshowsaseriesofsevensteps.It
impulsive perturbations in different directions as well as mass displaysestimatedanddesiredeCMPandDCMtrajectoriesinx
estimationerrorsalsoshowedaveryrobustperformanceofthe (forward)andy (sideward)direction.TheestimatedDCMand
simulatedrobot.Therobustnessincreasesforshortertimesper eCMP were attained via a Kalman filter [29] and by mapping
step t and bigger DCM gains k . Fig. 16 shows the overall joint torques to ground reaction forces. Apart from deviations
step ξ
controlframeworkusedforthesimulation. related to the foot touch-downs, both eCMP and DCM tra-
jectories are tracked well. The eCMP transition during DS is
continuous,resultingincontinuouslegforcesandjointtorques.
B. Whole-BodySimulationsandExperiments
TheDCMtrajectorygeneratorsfromSectionIVandtheas-
IX. CONCLUSIONANDFUTUREWORK
sociated DCM feedback control (32) were tested in numerous
simulationsandexperimentswithDLR’shumanoidrobotTORO Wehavedemonstratedacontrolframeworkforbipedalwalk-
[31]andIHMC’sAtlasrobot[5]. ingonuneventerrain.Weextendedtheconceptof“DCM”[17]
We carried out simulations in OpenHRP3 [32] in which to 3-D and used it to derive methods for planning and track-
TORO walks over a set of stairs (see Fig. 17). The desired ing of 3-D DCM trajectories in real-time. We proposed two
and real (three-dimensional) DCM and eCMP trajectories are DCMtrajectorygeneratorsforCDSandHTtransitions,which
showninFig.18.TheDCMtrajectoriesaretrackedaccurately, leadtocontinuouslegforces(andthusjointtorques)andallow
andtheeCMPtransitionsaresmoothduringDS. for toe-off motion during DS. An asymptotically stable DCM
DuringthepreparationsforDARPA’sVirtualRoboticsChal- trackingcontrollerwasproposed,anditsrobustnesswithrespect
lenge(VRC)[29],theCDStrajectorygenerator(SectionIV-A) tomodeluncertaintieswasthoroughlyexamined.Additionally,
was first developed and subsequently evolved into the HT tra- weoutlinedapossibleQPformulationwhichassuresfeasibility
jectory generator (Section IV-B). Based on the latter, the sim- ofthefinallycommandedcontroloutputs.Moreover,weintro-
ulatedAtlasrobotcouldachieveamaximumsteplengthofup duced a method for step adjustment on uneven terrain, which
to 70 cm [see Fig. 19 (left)] in both IHMC’s simulation envi- resultsinrobustwalkingofhighlyunderactuatedrobotmodels.
ronment[33]andtheofficialVRCsimulatorGazebo[34].The The capabilities of the control framework were demonstrated
algorithmsdescribedinthispaperwerealsousedfortheDARPA in simulations and experiments. The derivation of the trajec-
RoboticsChallengeTrials2013[35].Amongstothers,IHMC’s torygeneratorsandcontrollerswasfacilitatedbythesimplicity
Authorized licensed use limited to: Japan Advanced Institute of Science and Tech. Downloaded on June 06,2026 at 07:40:37 UTC from IEEE Xplore. Restrictions apply.

ENGLSBERGERetal.:THREE-DIMENSIONALBIPEDALWALKINGCONTROLBASEDONDIVERGENTCOMPONENTOFMOTION 367
Fig.19. Left:Atlasrobot[5]doing70cmstepsinIHMC’ssimulationenvi-
ronment(SimulationConstructionSet[33])usingtoe-offmotion.Right:Physical
AtlasrobotwalkingovercinderblocksduringDRCTrials.
| Fig. 17.     | OpenHRP3 simulation | [32] of     | DLR’s humanoid | robot TORO.         |     |     |     |     |
| ------------ | ------------------- | ----------- | -------------- | ------------------- | --- | --- | --- | --- |
| Walking over | a set of stairs     | of variable | height. (step  | height differences: |     |     |     |     |
[+12,+12,+12,−12,−12,−12,+10,+5,+3,−18]cm).
Fig.20. ExperimentalresultsofIHMC’sAtlasrobotwalkingduringDRC
Trials.Pink/red:estimated/desiredeCMP,blue/black:estimated/desiredDCM.
| Fig. 18. | OpenHRP3 simulation | of humanoid | robot TORO. | Top: desired |     |     |     |     |
| -------- | ------------------- | ----------- | ----------- | ------------ | --- | --- | --- | --- |
(black)andrealDCMs,Bottom:desired(black)andrealeCMPs. ACKNOWLEDGMENT
J.EnglsbergerwouldliketothankJ.Prattandhiscolleagues
|     |     |     |     |     | at IHMC’s robotics | laboratory | for welcoming | him for a three- |
| --- | --- | --- | --- | --- | ------------------ | ---------- | ------------- | ---------------- |
oftheDCMdynamics(firstorder).TheproposedDCM-based
monthresearchvisitduringDARPA’sVRCin2013.
| walking control | framework | stands | out with regard | to compre- |     |     |     |     |
| --------------- | --------- | ------ | --------------- | ---------- | --- | --- | --- | --- |
hensiblenessandlowcomputationalcost.
Our future work includes the use of the proposed control REFERENCES
| strategies | on DLR’s humanoid | TORO | [31]. In | particular, we |     |     |     |     |
| ---------- | ----------------- | ---- | -------- | -------------- | --- | --- | --- | --- |
[1] S.DubowskyandE.Papadopoulos,“Thekinematics,dynamics,andcon-
plantoembedtheproposedDCM-basedwalkingcontrollersinto troloffree-flyingandfree-floatingspaceroboticsystems,”IEEETrans.
aninversedynamics-basedwhole-bodycontrolframeworkand Robot.Autom.,vol.9,no.5,pp.531–543,Oct.1993.
[2] P.-B.Wieber,“Holonomyandnonholonomyinthedynamicsofarticulated
| to examine | its robustness. | That way | our currently | admittance- |     |     |     |     |
| ---------- | --------------- | -------- | ------------- | ----------- | --- | --- | --- | --- |
motion,”FastMotionsinBiomechanicsandRobotics(LectureNotesin
based walking will evolve to force-controlled walking (TORO ControlandInformationSciences),vol.340.Berlin,Germany:Springer,
canbetorque-controlled),whichwepresumetobemorerobust 2006,pp.411–425.
[3] T.Sugihara,Y.Nakamura,andH.Inoue,“Realtimehumanoidmotiongen-
duetoitscompliantbehavior.Also,weplantoworkonwalking erationthroughZMPmanipulationbasedoninvertedpendulumcontrol,”
onunevengroundandpushrecovery. inProc.IEEEInt.Conf.Robot.Autom.,2002,pp.1404–1409.
Authorized licensed use limited to: Japan Advanced Institute of Science and Tech. Downloaded on June 06,2026 at 07:40:37 UTC from IEEE Xplore.  Restrictions apply.

368 IEEETRANSACTIONSONROBOTICS,VOL.31,NO.2,APRIL2015
[4] S. Kajita, F. Kanehiro, K. Kaneko, K. Fujiwara, K. Harada, K. Yokoi, [27] M.B.Popovic,A.Goswami,andH.Herr,“Groundreferencepointsin
andH.Hirukawa,“Bipedwalkingpatterngenerationbyusingpreview leggedlocomotion:Definitions,biologicaltrajectoriesandcontrolimpli-
controlofzero-momentpoint,”inIEEEInt.Conf.Robot.Autom.,2003, cations,”Int.J.Robot.Res.,vol.24,no.12,pp.1013–1032,2005.
pp.1620–1626. [28] J. Englsberger, T. Koolen, S. Bertrand, J. Pratt, C. Ott, and A. Albu-
[5] Atlas—the agile anthropomorphic robot. (2015). [Online]. Available: Scha¨ffer,“Trajectorygenerationforcontinuouslegforcesduringdouble
http://www.bostondynamics.com/robot_Atlas.html supportandheel-to-toeshiftbasedondivergentcomponentofmotion,”in
[6] M.VukobratovicandY.Stepanenko,“Onthestabilityofanthropomorphic Proc.IEEE/RSJInt.Conf.Intell.RobotsSyst.,2014,pp.4022–4029.
systems,”Math.Biosci.,vol.15,pp.1–37,1972. [29] T. Koolen, J. Smith, G. Thomas, S. Bertrand, J. Carff, N. Mertins,
[7] K. Mitobe, G. Capi, and Y. Nasu, “Control of walking robots based D. Stephen, P. Abeles, J. Englsberger, S. McCrory, et al., “Summary
on manipulation of the zero moment point,” Robotica, vol. 18, no. 6, ofteamihmc’svirtualroboticschallengeentry,”inProc.Int.Conf.Hu-
pp.651–657,2000. manoidRobots,2013,pp.307–314.
[8] B.StephensandC.Atkeson,“Pushrecoverybysteppingforhumanoid [30] L.Righetti,J.Buchli,M.Mistry,M.Kalakrishnan,andS.Stefan,“Optimal
robotswithforcecontrolledjoints,”inProc.IEEE-RASInt.Conf.Hu- distributionofcontactforceswithinversedynamicscontrol,”Int.J.Robot.
manoidRobots,2010,pp.52–59. Res.,vol.32,no.3,pp.280–298,2013.
[9] P.-B.Wieber,“Trajectoryfreelinearmodelpredictivecontrolforstable [31] J.Englsberger,A.Werner,C.Ott,B.Henze,M.A.Roa,G.Garofalo,
walkinginthepresenceofstrongperturbations,”inProc.IEEE-RASInt. R. Burger, A. Beyer, O. Eiberger, K. Schmid, and A. Albu-
Conf.HumanoidRobots,2006,pp.137–142. Schffer,“Overview of the torque-controlled humanoid robot toro,” in
[10] K. Nishiwaki and S. Kagami, “Online walking control system for hu- IEEE-RASInt.Conf.HumanoidRobots,pp.916–923,2014.
manoidswithshortcyclepatterngeneration,”Int.J.Robot.Res.,vol.28, [32] F.Kanehiro,K.Fujiwara,S.Kajita,K.Yokoi,K.Kaneko,H.Hirukawa,
no.6,pp.729–742,2009. Y. Nakamura, and K. Yamane, “Open architecture humanoid robotics
[11] T. Sugihara, “Standing stabilizability and stepping maneuver in planar platform,”inProc.IEEEInt.Conf.Robot.Autom.,2002,pp.24–30.
bipedalismbasedonthebestCOM-ZMPregulator,”inProc.IEEEInt. [33] “Simulation construction set—IHMC’s simulation environment for hu-
Conf.Robot.Autom.,2009,pp.1966–1971. manoidrobots.(2015).[Online].Available:http://ihmc.us/groups/scs/
[12] S.Kajita,M.Morisawa,K.Miura,S.Nakaoka,K.Harada,K.Kaneko, [34] Gazebo—amulti-robotsimulatorforoutdoorenvironments.(2015).[On-
F.Kanehiro,andK.Yokoi,“Bipedwalkingstabilizationbasedonlinear line].Available:http://gazebosim.org
invertedpendulumtracking,”inProc.IEEE/RSJInt.Conf.Intell.Robots [35] “Darpa robotics challenge trials 2013. (2015). [Online]. Available:
Syst.,2010,pp.4489–4496. http://www.theroboticschallenge.org/
[13] A.L.Hof,“The‘extrapolatedcenterofmass’conceptsuggestsasim-
ple control of balance in walking,” Human Movement Sci., vol. 27,
pp.112–125,2008. Johannes Englsberger received the Dipl.-Ing. de-
[14] J.Pratt,J.Carff,S.Drakunov,andA.Goswami,“Capturepoint:Astep greeinmechanicalengineeringfromTechnicalUni-
towardhumanoidpushrecovery,”inProc.IEEE-RASInt.Conf.Humanoid versityofMunich,Munich,Germany,in2009.Since
Robots,2006,pp.200–207. then,hehasbeenworkingtowardthePh.D.degree
[15] T. Koolen, T. D. Boer, J. Rebula, A. Goswami, and J. E. Pratt, withtheGermanAerospaceCenter(DLR),Institute
“Capturability-basedanalysisandcontrolofleggedlocomotion.Part1: ofRoboticsandMechatronics,Wessling,Germany.
Theoryandapplicationtothreesimplegaitmodels,”Int.J.ofRobot.Res., Hisresearchinterestsincludebipedalwalkingand
vol.31,no.9,pp.1094–1113,2012. runningcontrol,humanoidwhole-bodycontrol,and
[16] J. E. Pratt, T. Koolen, T. D. Boer, J. Rebula, S. Cotton, J. Carff, mechanicaldesign.
M.Johnson,andP.Neuhaus,“Capturability-basedanalysisandcontrolof
leggedlocomotion,Part2:Applicationtom2v2,alower-bodyhumanoid,”
Int.J.RoboticsRes.,vol.31,no.10,pp.1117–1133,2012.
[17] T. Takenaka, T. Matsumoto, and T. Yoshiike, “Real time motion gen- Christian Ott received the Dipl.-Ing. degree in
eration and control for biped robot, 1st report: Walking gait pattern mechatronicsfromJohannesKeplerUniversity,Linz,
generation,” in Proc. IEEE/RSJ Int. Conf. Intell. Robots Syst., 2009, Austria,in2001andtheDr.-Ing.degreeincontrol
pp.1084–1091. engineering from Saarland University, Saarbrcken,
[18] J. Englsberger, C. Ott, M. A. Roa, A. Albu-Scha¨ffer, and Germany,in2005.
G. Hirzinger, “Bipedal walking control based on capture point dy- From2001to2007,hewaswithDLR,Institute
namics,” in Proc. IEEE/RSJ Int. Conf. Intell. Robots Syst., 2011, ofRoboticsandMechatronics,Wessling,Germany.
pp.4420–4427. FromMay2007toJune2009,hewasProjectAs-
[19] J.EnglsbergerandC.Ott,“IntegrationofverticalCOMmotionandangular sistantProfessorwiththeDepartmentofMechano-
momentuminanextendedcapturepointtrackingcontrollerforbipedal Informatics, University of Tokyo, Tokyo, Japan.
walking,” in Proc. IEEE-RAS Int. Conf. Humanoid Robots, 2012, pp.
Since then, he has been the Team Leader with the
183–189. HelmholtzYoungInvestigatorsGroupfor“DynamicControlofLeggedHu-
[20] M.Morisawa,S.Kajita,F.Kanehiro,K.Kaneko,K.Miura,andK.Yokoi, manoidRobots”atDLR.InJanuary2014,hebecametheHeadoftheDepartment
“Balance control based on capture point error compensation for biped ofAnalysisandControlofAdvancedRoboticSystemsatDLR.Hisresearch
walking on uneven terrain,” in Proc. IEEE-RAS Int. Conf. Humanoid interestsincludenonlinearrobotcontrol,flexiblejointrobots,impedancecon-
Robots,2012,pp.734–740. trol,andhumanoidmanipulation.
[21] K.Seo,J.Kim,andK.Roh,“Towardsnaturalbipedalwalking:Virtual
gravitycompensationandcapturepointcontrol,”inProc.IEEE/RSJInt.
Conf.Intell.RobotsSyst.,2012,pp.4019–4026.
[22] J.Englsberger,C.Ott,andA.Albu-Scha¨ffer,“Three-dimensionalbipedal AlinAlbu-Scha¨fferreceivedtheGraduationdegree
walkingcontrolusingdivergentcomponentofmotion,”inProc.IEEE/RSJ inelectricalengineeringfromTechnicalUniversity
Int.Conf.Intell.RobotsSyst.,2013,pp.2600–2607. ofTimisoara,Timisoara,Romania,in1993andthe
[23] Y.ZhaoandL.Sentis,“Athreedimensionalfootplacementplannerforlo- Ph.D.degreeinautomaticcontrolfromtheTechnical
comotioninveryroughterrains,”inProc.IEEE-RASInt.Conf.Humanoid UniversityofMunich(TUM),Munich,Germany,in
Robots,2012,pp.726–733. 2002.
[24] A.D.Kuo,“Energeticsofactivelypoweredlocomotionusingthesimplest Since2012,hehasbeentheHeadoftheDLR’s
walkingmodel,”J.Biomech.Eng.,vol.124,pp.113–120,2002. Institute of Robotics and Mechatronics, Wessling,
[25] Y.Ogura,K.Shimomura,H.Kondo,A.Morishima,T.Okubo,S.Momoki, Germany.Moreover,heisaProfessoratTUM,hold-
H.okLim,andA.Takanishi,“Human-likewalkingwithkneestretched, ingtheChairfor“SensorbasedRoboticSystemsand
heel-contactandtoe-offmotionbyahumanoidrobot,”inProc.IEEE/RSJ IntelligentAssistanceSystems”attheComputerSci-
Int.Conf.Intell.RobotsSyst.,Oct.2006,pp.3976–3981. ence Department. His research interests include robot design, modeling and
[26] J.SlotineandW.Li,“Ontheadaptivecontrolofrobotmanipulators,”Int. control,flexiblejoint,andvariablecompliancerobotsformanipulationandlo-
J.Robot.Res.,vol.6,no.3,pp.49–59,1987. comotion,physicalhuman–robotinteraction,bioinspiredrobotdesign.
Authorized licensed use limited to: Japan Advanced Institute of Science and Tech. Downloaded on June 06,2026 at 07:40:37 UTC from IEEE Xplore. Restrictions apply.