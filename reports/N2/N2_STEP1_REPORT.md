# N2, Step 1 — Anatomical Mesh Sources: Licence and Content Audit

- Date: 2026-11-17
- Plan: `docs/NEXT_RELEASE_PLAN.md`, N2. **No mesh was downloaded or imported.**
- **What was read:**
  - licence pages and files;
  - the BodyParts3D parts lists (names only, 128 KB and 59 KB);
  - repository listings.
- **Record:** `data/sources/anatomical_meshes_audit.yaml`, with the md5 of every text read.

## 1. Candidates

| Source | Licence | Forearm and hand muscles | Tendons | Upper-limb nerves | Verdict |
|---|---|---|---|---|---|
| **BodyParts3D 4.0** (DBCLS) | **CC BY 4.0** on the current page. The same page still links the older CC BY-SA 2.1 Japan, so it contradicts itself | **Yes: 27 of the 28 catalog muscles.** Palmaris brevis is missing (not simulated anyway). The lumbricals and interossei are one set per hand, not one per digit | Not separate parts; unknown until the meshes are inspected | **None.** It lists cranial nerves only | **Best source for muscles** |
| **Z-Anatomy** (Blender) | CC BY-SA 4.0 (its `License.txt`) | Derived from BodyParts3D; contents unknown without downloading the 87 MB file | Unknown | Unknown | Only if BodyParts3D is not enough |
| **Open 3D Model**, AnatomyTOOL | CC BY-SA, **not verified** | Upper limb, according to search results | ? | **A median nerve with its branches, according to search results** | **The only nerve candidate. Its site had an expired certificate, and the warning was not bypassed** |
| NIH 3D hand template | CC BY 4.0 | No: a whole-hand template from MRI | No | No | Not suitable |
| VOXEL-MAN Upper Limb | CC BY-NC-ND | Yes | ? | ? | **Excluded:** "no derivatives" forbids fitting to our skeleton |

## 2. Findings

1. **Muscle shapes have a good source:** BodyParts3D, under the licence that is easiest to use (CC BY 4.0). The page's self-contradiction should be settled by asking DBCLS before any redistribution.
2. **No verified nerve source was found.** BodyParts3D has no limb nerves. The one candidate (the Open 3D Model project) could not be read safely.
3. **The meshes come from one other body** (an adult male). Our bones come from MoBL-ARMS, so every mesh must be fitted to our skeleton. A fitted shape is an approximation.
4. **The lumbricals and interossei come as one set per hand.** They cannot be split to match our per-digit actuators without cutting the meshes by hand, and that cutting would be our own invention.
5. **A summarising tool was wrong:** it reported that FCU, palmaris longus, ECRB, EPL and others were missing from BodyParts3D. Searching the list directly found them all. Every content claim in this report comes from the list itself.

## 3. Recommendation for step 2

| Item | Recommendation |
|---|---|
| Muscles | BodyParts3D 4.0, right side, using the identifiers in the audit file |
| Nerves | Wait until the Open 3D Model page can be verified. Until then, nerves stay schematic |
| Storage | Like the bone geometry: **meshes stay out of git**. The 136 MB archive is processed on Colab; only a small file with the selected, simplified meshes comes back for the local viewer |
| Fitting | Fit the BodyParts3D bones to our bones by rigid registration, then carry the muscles with them. Report the fitting error |
| Motion | Bend each muscle mesh along its path computed in MuJoCo. Labelled **"illustrative shape, not computed"**, with a switch back to the tubes |

## 4. Decisions for the owner

1. **Approve step 2 with BodyParts3D for the muscles?**
2. **Nerves:** accept waiting until the Open 3D Model page can be verified? You could also open the page yourself in your browser and confirm its licence.
3. **Optionally ask DBCLS** about the licence contradiction (CC BY 4.0 versus CC BY-SA 2.1 Japan). This is needed only if the meshes are ever published.
