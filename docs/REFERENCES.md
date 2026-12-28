# Scientific and Technical References

Access date for all web sources: 2026-10-31 unless stated. "Retrieved" says what was actually read; claims elsewhere in the project may rely only on what was retrieved.

## Reference model
1. MyoSim repository, commit `93b0ca8f4ec90c9899ee7f05fee561e9911da91b` (v0.2.3). https://github.com/MyoHub/myo_sim. Apache-2.0. Retrieved: full repository.
2. Caggiano V, Wang H, Durandau G, Sartori M, Kumar V. *MyoSuite — A contact-rich simulation suite for musculoskeletal motor control.* arXiv:2205.13600 (2022). Retrieved: full text (HTML), §3.1. Requested citation by upstream.
3. *Towards Embodied AI with MuscleMimic.* arXiv:2603.25544 (2026). Requested citation by upstream. Not retrieved.

## Models MyoHand derives from
4. Holzbaur KRS, Murray WM, Delp SL. A model of the upper extremity for simulating musculoskeletal surgery and analyzing neuromuscular control. *Ann Biomed Eng* 2005;33(6):829–840. doi:10.1007/s10439-005-3320-7. Not retrieved yet; needed for P3.
5. Saul KR, Hu X, Goehler CM, Vidt ME, Daly M, Velisar A, Murray WM. Benchmarking of dynamic simulation predictions in two software platforms using an upper limb musculoskeletal model. *Comput Methods Biomech Biomed Eng* 2015;18(13):1445–1458. doi:10.1080/10255842.2014.916698. Retrieved: abstract.
6. Lee JH, Asakawa DS, Dennerlein JT, Jindrich DL. Finger muscle attachments for an OpenSim upper-extremity model. *PLoS ONE* 2015;10(4):e0121712. doi:10.1371/journal.pone.0121712. Retrieved: full text (journals.plos.org; Tables 2–6 used in P8). Correction: PMC9020702, **not retrieved** (PMC bot check).
7. SimTK projects: MoBL-ARMS https://simtk.org/projects/upexdyn (BSD-3, non-commercial only; text in `data/provenance/licenses/`); 2nd-Hand https://simtk.org/projects/hand_muscle (MIT). Model files obtained 2026-10-31 and parsed (`data/reference_osim_inventory.json`).

## Independent comparison models (MyoHand is NOT derived from these)
8. Mirakhorlo M, Van Beek N, Wesseling M, Maas H, Veeger HEJ, Jonkers I. A musculoskeletal model of the hand and wrist: model definition and evaluation. *Comput Methods Biomech Biomed Eng* 2018;21(9):548–557. doi:10.1080/10255842.2018.1490952. PMID 30257101. Retrieved: abstract. 23 DoF, 43 muscles, 19 segments, carpals as one segment, single-cadaver data.
9. McFarland DC, Binder-Markey BI, Nichols JA, Wohlman SJ, de Bruin M, Murray WM. A musculoskeletal model of the hand and wrist capable of simulating functional tasks. *IEEE Trans Biomed Eng* 2023;70(5):1424–1435. doi:10.1109/TBME.2022.3217722. PMID 36301780. Retrieved: abstract.

## Range-of-motion references (P3)
13. Ryu J, Cooney WP, Askew LJ, An KN, Chao EY. Functional ranges of motion of the wrist joint. *J Hand Surg Am* 1991;16(3):409–419. Retrieved: abstract-level results via search summary (40 subjects; ADL maxima 60° extension, 54° flexion, 40° ulnar, 17° radial deviation). Full text not retrieved.
14. Bain GI, Polites N, Higgs BG, Heptinstall RJ, McGrath AM. The functional range of motion of the finger joints. *J Hand Surg Eur* 2015;40(4):406–411. doi:10.1177/1753193414533754. Retrieved: abstract-level results via repository record (functional MCP 19–71°, PIP 23–87°, DIP 10–64°).
15. Hume MC, Gellman H, McKellop H, Brumfield RH. Functional range of motion of the joints of the hand. *J Hand Surg Am* 1990;15(2):240–243. Identified; numeric results **not** retrieved and not used.

## Moment-arm validation references (P8)
16. Garland AK, Shah DS, Kedgley AE. Wrist tendon moment arms: quantification by imaging and experimental techniques. *J Biomech* 2018;68:136–140. doi:10.1016/j.jbiomech.2017.12.024. CC BY 4.0. Retrieved: full text. Table 1 used.
17. An KN, Ueba Y, Chao EY, Cooney WP, Linscheid RL. Tendon excursion and moment arm of index finger muscles. *J Biomech* 1983;16(6):419–425. Not retrieved; used only as quoted by Lee 2015.

## Tools
10. MyoConverter documentation. https://myoconverter.readthedocs.io. Retrieved: pipeline and limitations pages (via search summary).
11. MuJoCo 3.17.0 documentation. https://mujoco.readthedocs.io. Muscle model, tendons, actuators.
12. Godot 4.7 documentation. https://docs.godotengine.org.

## To retrieve before P2/P3 claims
- Wu G et al. ISB recommendation on definitions of joint coordinate systems … Part II: shoulder, elbow, wrist and hand. *J Biomech* 2005;38(5):981–992.
- An KN et al. 1979 (finger tendon attachments) and An 1983 numeric tables.
- A standard anatomy text (canonical names, attachments).
- Published wrist/finger ROM sources.

For every parameter used in the model: add full bibliographic details, DOI, access date, and the relevant page/figure/table.

## Added muscles, joint stiffness and force comparison (fixes, retrieved 2026-11-01)
- Mirakhorlo M, Visser JMA, Goislard de Monsabert BAAX, van der Helm FCT, Maas H, Veeger HEJ. Anatomical parameters for musculoskeletal modeling of the hand and wrist. *International Biomechanics* 2016;3(1):40–49. doi:10.1080/23335432.2016.1191373. Data: doi:10.6084/m9.figshare.4434791.v1. Retrieved: full text and supplement.
- O'Brien TD, Reeves ND, Baltzopoulos V, Jones DA, Maganaris CN. In vivo measurements of muscle specific tension in adults and children. *Exp Physiol* 2010;95(1):202–210. doi:10.1113/expphysiol.2009.048967. Retrieved: abstract via search result only.
- Formica D, Charles SK, Zollo L, Guglielmelli E, Hogan N, Krebs HI. The passive stiffness of the wrist and forearm. *J Neurophysiol* 2012;108(4):1158–1166. doi:10.1152/jn.01014.2011. Retrieved: full text.
- Shi XQ, Heung HL, Tang ZQ, Tong KY, Li Z. Verification of finger joint stiffness estimation method with soft robotic actuator. *Front Bioeng Biotechnol* 2020;8:592637. doi:10.3389/fbioe.2020.592637. Retrieved: full text, by automated summary.
- Binder-Markey BI, Murray WM. Incorporating the length-dependent passive-force generating muscle properties of the extrinsic finger muscles into a wrist and finger biomechanical musculoskeletal model. *J Biomech* 2017;61:250–257. doi:10.1016/j.jbiomech.2017.06.026. Retrieved: author manuscript (PMC5597339), Table 1.
- Kamper DG, Hornby TG, Rymer WZ. Extrinsic flexor muscles generate concurrent flexion of all three finger joints. *J Biomech* 2002;35(12):1581–1589. doi:10.1016/S0021-9290(02)00229-4. Retrieved: abstract only; damping values taken from two agreeing citations and confirmed in the next entry (`data/sources/hand_segment_dynamics.yaml`).
- Kamper DG, Rymer WZ. A biomechanical simulation of the effect of the extrinsic flexor muscles on finger joint flexion. *Proc 23rd Annual Conference IEEE/EMBS*, Istanbul, 2001. DTIC ADA410208, https://apps.dtic.mil/sti/pdfs/ADA410208.pdf. Retrieved: full text (file supplied by the project owner on 2026-12-26), Table I.
- Tsakonas P, Evans ND, Hardwicke J, Chappell MJ. Parameter estimation of a model describing the human fingers. *Healthc Technol Lett* 2023;11(1):1–15. doi:10.1049/htl2.12070. Retrieved 2026-12-26: full text (PMC10869888), Tables 1–7.
- Jindrich DL, Zhou Y, Becker T, Dennerlein JT. Non-linear viscoelastic models predict fingertip pulp force-displacement characteristics during voluntary tapping. *J Biomech* 2003;36(4):497–503. doi:10.1016/S0021-9290(02)00438-4. Retrieved 2026-12-26: Table 2 (`data/sources/fingertip_pulp.yaml`).
- Li ZM, Davis G, Gustafson NP, Goitz RJ. A robot-assisted study of intrinsic muscle regulation on proximal interphalangeal joint stiffness by varying metacarpophalangeal joint position. *J Orthop Res* 2006;24(3):407–415. doi:10.1002/jor.20046. Retrieved: not retrieved; value as cited by Tsakonas et al. 2023, Table 6.
- Dionysian et al. 2005, doi:10.1016/j.jhsa.2004.10.010 (stiffness of the PIP joint, 89 adults). Retrieved: abstract only; full bibliographic details not checked.
- Friedman J, Flash T. Trajectory of the index finger during grasping. *Exp Brain Res* 2009;196(4):497–509. doi:10.1007/s00221-009-1878-2. Retrieved 2026-12-28: full text (author's PDF); equation 12 used for the moving target of the task `pinch`.
- Nataraj R, Evans PJ, Seitz WH, Li ZM. Pathokinematics of precision pinch movement associated with carpal tunnel syndrome. *J Orthop Res* 2014;32:786. doi:10.1002/jor.22600. Retrieved 2026-12-28: page PMC4010872, sentences on timing only. Pinch cycles of 2 s were set by a metronome; no value taken.
- Sharma N, Venkadesan M. Finger stability in precision grips. *Proc Natl Acad Sci USA* 2022;119(12):e2122903119. doi:10.1073/pnas.2122903119. Retrieved 2026-12-26: first part of the page at https://pmc.ncbi.nlm.nih.gov/articles/PMC8944252, by an automated reader; the rest was read only as a summary and is not used.
- Cui L, Perreault EJ, Maas H, Sandercock T. Modeling short-range stiffness of feline lower hindlimb muscles. *J Biomech* 2008;41(9):1945–1952. doi:10.1016/j.jbiomech.2008.03.024. Retrieved 2026-12-26: first part of the page (PMC2488157), by an automated reader (`data/sources/muscle_short_range_stiffness.yaml`).
- Hu X, Murray WM, Perreault EJ. Muscle short-range stiffness can be used to estimate the endpoint stiffness of the human arm. *J Neurophysiol* 2011;105(4):1633–1641. doi:10.1152/jn.00537.2010. Retrieved 2026-12-26: first part of the page (PMC3075303), by an automated reader (`data/sources/muscle_short_range_stiffness.yaml`).
- Wu JZ, Li ZM, Cutlip RG, An KN. A simulating analysis of the effects of increased joint stiffness on muscle loading in a thumb. *BioMed Eng OnLine* 2009;8:41. doi:10.1186/1475-925X-8-41. Retrieved: abstract in PMC (PMC2804669), which states the values are assumed.
- Park CY, Yim HW, Koo JW, Ahn BY, Baag YM, Lee KS. Normative data of grip and pinch strength for screening of cumulative trauma disorders. *Korean J Occup Environ Med* 1998;10(3):362–378. doi:10.35371/kjoem.1998.10.3.362. Retrieved: abstract, means only.
- Smutz WP, Kongsayreepong A, Hughes RE, Niebur G, Cooney WP, An KN. Mechanical advantage of the thumb muscles. *J Biomech* 1998;31(6):565–570. Retrieved: not retrieved; only its reported muscle actions as summarised elsewhere. Used for expected signs, not for numbers.

## Neuromuscular expansion (M1–M6, retrieved 2026-11-07 to 2026-11-17)
- Federative International Programme for Anatomical Terminology (FIPAT). *Terminologia Anatomica*, 2nd edition, vocabulary 2.07. Read through the TA2 Viewer, https://ta2viewer.openanatomy.org/. Licence: see `docs/THIRD_PARTY_NOTICES.md`.
- Gray H; Lewis WH (ed.). *Anatomy of the Human Body*, 20th edition. Philadelphia: Lea & Febiger, 1918. Internet Archive item `anatomyofhumanbo1918gray`. Retrieved: OCR text; pages 445–465 used.
- Roy J, Henry BM, Pękala PA, et al. Median and ulnar nerve anastomoses in the upper limb: a meta-analysis. *Muscle Nerve* 2016;54(1):36–47. doi:10.1002/mus.24993. Retrieved: abstract figures via search only.
- Millard M, Uchida T, Seth A, Delp SL. Flexing computational muscle: modeling and simulation of musculotendon dynamics. *J Biomech Eng* 2013;135(2):021005. doi:10.1115/1.4023390. Not retrieved; it is the form MuJoCo's activation dynamics follow (`docs/MUSCLE_MODEL_EQUATIONS.md`).
- Holzbaur KRS, Murray WM, Gold GE, Delp SL. Upper limb muscle volumes in adult subjects. *J Biomech* 2007;40(4):742–749. doi:10.1016/j.jbiomech.2006.11.011. Retrieved 2026-12-25: full text (authors' laboratory page); Table 2 used for the spread of muscle size between people.
- MuJoCo 3.17.0, `src/engine/engine_util_misc.c` (`mju_muscleGain`, `mju_muscleBias`, `mju_muscleDynamics`). Apache-2.0. Retrieved 2026-11-07, md5 `9b441679…`; read to document the equations, not copied.
- Potvin JR, Fuglevand AJ. A motor unit-based model of muscle fatigue. *PLoS Comput Biol* 2017;13(6):e1005581. doi:10.1371/journal.pcbi.1005581. Retrieved: full text (JATS XML).
- Fuglevand AJ, Winter DA, Patla AE. Models of recruitment and rate coding organization in motor-unit pools. *J Neurophysiol* 1993;70(6):2470–2488. doi:10.1152/jn.1993.70.6.2470. **Not retrieved** (publisher bot check); its contraction-time form was identified by reproduction.
- Jarque-Bou NJ, Atzori M, Müller H. A large calibrated database of hand movements and grasps kinematics. *Sci Data* 2020;7:12. doi:10.1038/s41597-019-0349-2. Data: doi:10.5281/zenodo.3480074. Retrieved: full text (Europe PMC, PMC6952409).
- Gracia-Ibáñez V, Vergara M, Buffi JH, Murray WM, Sancho-Bru JL. Across-subject calibration of an instrumented glove to measure hand movement for clinical purposes. *Comput Methods Biomech Biomed Engin* 2017;20(6):587–597. doi:10.1080/10255842.2016.1265950. Not retrieved; its precision figure (below 5°) is cited as reported by Jarque-Bou et al. 2020.
- Atzori M, Gijsberts A, Castellini C, et al. Electromyography data for non-invasive naturally-controlled robotic hand prostheses. *Sci Data* 2014;1:140053. doi:10.1038/sdata.2014.53. Cited for Ninapro DB1/DB2; data not used.
- Pizzolato S, Tagliapietra L, Cognolato M, Reggiani M, Müller H, Atzori M. Comparison of six electromyography acquisition setups on hand movement classification tasks. *PLoS ONE* 2017;12(10):e0186132. doi:10.1371/journal.pone.0186132. Cited for Ninapro DB5; data not used.
