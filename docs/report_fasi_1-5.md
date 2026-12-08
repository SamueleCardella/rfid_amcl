# rfid_amcl: modifiche delle Fasi 1-5

Resoconto delle modifiche al filtro a particelle, fase per fase e classe per classe, per orientarsi nel codice modificato prima di committarlo. Le modifiche partono dal commit `59cfb87` e non sono ancora committate. Il codice compila senza warning nel container `rfid_localization` e i 16 test unitari passano.

Quattro dei cinque problemi osservati sono risolti. La convergenza da una posa iniziale sbagliata è risolta solo in parte: da 0,5 e 1 m ora converge, da 2 m no.

## Risultati

Stesso bag `clean_01` (odometria perfetta, rumore di fase 0,01 rad), seed fisso, uscita della Fase 5 attiva. "Converge" vuol dire che l'errore resta sotto 25 cm fino alla fine.

| Errore iniziale | Codice originale | Finale, nuvola da covarianza RViz | Finale, nuvola stretta |
|---|---|---|---|
| 0 m | RMSE 20,5 cm | RMSE 14 cm | **RMSE 0,5 cm** |
| 0,5 m | non converge (68 cm) | **converge dopo 1,3 m**, RMSE 5 cm | non converge |
| 1 m | non converge (93 cm) | **converge dopo 1,1 m**, RMSE 15 cm | – |
| 2 m | non converge | non converge (140 cm) | – |

| Comportamento | Originale | Finale |
|---|---|---|
| Salto tra due pose consecutive (99° percentile) | 28-59 cm | **1 cm** |
| Salto massimo | 43-132 cm | 1,4 cm; più due salti voluti di rilocalizzazione (78 e 145 cm, nei casi da 1 e 2 m) |
| Movimento della posa da fermo | 10-15 cm | **0,5 mm** (lo scorrimento reale dell'odometria) |
| Particelle | 900 fisse | 3000 all'avvio, 300 a convergenza |

Il compromesso sulla nuvola iniziale è regolabile con `use_initial_pose_covariance`:

- **`true` (default):** la nuvola segue la covarianza mandata da RViz (σ = 0,5 m). Recupera errori iniziali fino a circa 1 m, ma la precisione resta sui 5-15 cm.
- **`false`:** la nuvola usa σ = 4 cm. Precisione di 0,5 cm se la posa iniziale è giusta, ma nessun recupero se è sbagliata.

## Dove trovare cosa

- **Diff per fase**, da leggere una alla volta, in [diff_fasi/](diff_fasi/):
  - [fase1_bug.diff](diff_fasi/fase1_bug.diff)
  - [fase2_fermo.diff](diff_fasi/fase2_fermo.diff)
  - [fase3_sequenziale.diff](diff_fasi/fase3_sequenziale.diff)
  - [fase4_5_convergenza_uscita.diff](diff_fasi/fase4_5_convergenza_uscita.diff)

  Il diff complessivo è `git diff` più i file nuovi (`git status`). I diff per fase e questo report non sono tracciati: puoi cancellarli prima del commit.
- **Bag di riferimento**: `ws/bags/clean_01` (nel container `/home/ros/ws/bags/clean_01`).
- **Risultati** (JSON, grafici, log del nodo per ogni prova): `ws/bags/results/`. Il confronto finale è in `final.*`, `final_narrow.*` e `baseline_v2.*`.

---

## Fase 0: strumenti di misura

Due file nuovi in [scripts/](../scripts/), non installati dal build:

- **[drive_test_trajectory.py](../scripts/drive_test_trajectory.py)**: porta il robot in Gazebo lungo waypoint fissi, usando la posa vera di `/p3d_ground_truth`. Il percorso ha 8 s di attesa iniziale, due colonne di tag, curve sul posto, una sosta di 10 s e il corridoio nord. Serve a registrare bag ripetibili.
- **[benchmark_replay.py](../scripts/benchmark_replay.py)**: per ogni errore iniziale avvia il nodo, riproduce il bag con `--clock` e manda `/initialpose` (posa vera + errore, covarianza RViz). Poi calcola:
  - tempo e distanza di convergenza;
  - RMSE di posizione e yaw;
  - salto tra pose consecutive al netto del moto vero;
  - deviazione standard e ampiezza della posa da fermo (senza traslazione né rotazione);
  - numero di particelle, letto dal log.

  Opzioni utili: `--param nome:=valore` per cambiare parametri del nodo, `--init-sigma-xy` / `--init-sigma-yaw` per la covarianza, `--plot`. Per lanciare più prove in parallelo, ognuna va eseguita con un `ROS_DOMAIN_ID` diverso.

Ho messo le metriche qui invece di estendere `plot_localization_error.py`, come diceva il piano, così sono versionate nel repo.

Come si registra un bag nuovo, nel container, con Gazebo avviato:

```bash
ros2 bag record --use-sim-time -o <nome> /odom /rfid/tag_array /p3d_ground_truth /tf /tf_static /cmd_vel
python3 drive_test_trajectory.py
```

Prima va fatto il source di `install/setup.bash`, altrimenti il recorder non conosce `rfid_msgs` e salta `/rfid/tag_array`.

Come si misura una versione del filtro:

```bash
python3 benchmark_replay.py /home/ros/ws/bags/clean_01 --rate 2 --param random_seed:=1 --out /home/ros/ws/bags/results/<nome> --plot
```

## Fase 1: correzione dei bug

Molte di queste correzioni sono state poi riscritte nella Fase 3. Restano nel codice finale le ultime tre voci dell'elenco (pure virtual, distanza 3D, generatore unico), il fix del tag 04 e il seed.

- **`Phasor` / `Particle`**:
  - `computeLikelihood()` non è più chiamata nel ciclo sui tag: ogni lettura accumula solo il proprio tag, e la media si calcola una volta sola;
  - i campi di `Phasor` sono inizializzati;
  - il campione di riferimento entra nella somma, come nell'eq. 14 del paper: prima, con due campioni, C valeva sempre 1;
  - `m_likelihood` torna a 0 se nessun tag è valido.
- **`ParticleFilter::resample()`**: se la somma dei pesi è 0 non ricampiona più (prima clonava la prima particella).
- **`BaseMotionModel`**: `updateMotionModelOdometry` è ora virtuale pura. Il riferimento temporale nasce dal primo `/odom` dopo `start()`, non dall'orologio di sistema (con `use_sim_time` il primo dt valeva circa −1,8·10⁹ s).
- **Stima congelata dopo il ricampionamento**: provvisoriamente la stima avanzava con l'odometria; nella Fase 3 il problema sparisce alla radice.
- **Modello di fase**: distanza 3D (quota del tag − quota antenna) con braccio dell'antenna. Nuovi parametri `wavelength`, `antenna_x/y/z`.
- **Generatore casuale**: un solo `std::mt19937` per filtro, invece di crearne uno a ogni particella. Nuovo parametro `random_seed` (0 = casuale).
- **YAML**: il tag 04 ha y = 0,164 nel mondo Gazebo, ma nel file c'era 0,154. Quel centimetro vale circa 0,37 rad di errore di fase sistematico.

## Fase 2: robot fermo (punto 5)

**Causa misurata**: a robot fermo, nel twist di Gazebo `vy` supera 0,001 nel 6% dei messaggi e `wz` nel 2%. Il filtro quindi si "svegliava", spostava le particelle e accettava letture RFID.

- **`DifferentialMotionModel`** ([differential_motion_model.cpp](../src/rfid_amcl/differential_motion_model.cpp)), riscritto:
  - usa la **differenza di posa** tra messaggi `/odom` (non più twist × dt), espressa nel frame dell'ultima posa applicata;
  - la velocità per decidere se il robot è fermo viene da due pose consecutive: la posa del simulatore è molto meno rumorosa del suo twist;
  - il robot è fermo se v < `stationary_lin_vel` e ω < `stationary_ang_vel` per `stationary_time`; riparte appena una soglia è superata;
  - dopo un reset parte già "fermo", così le letture dei primi 0,3 s non passano;
  - da fermo la posa di riferimento non si aggiorna: un piccolo scorrimento viene applicato tutto insieme alla ripartenza.
- **`BaseMotionModel`** ([base_motion_model.h](../include/rfid_amcl/base_motion_model.h)): aggiunti `isStationary()`, `setStationaryThresholds()`, `reset()`. L'incremento è una struct `OdomIncrement {dx, dy, dyaw}` invece di un `PoseStamped`, e il puntatore al tf, che non era usato, è stato tolto.
- **`ParticleFilter::validPhase()`**: rifiuta le letture da fermo e confronta il timestamp con l'ultimo `/odom` ricevuto, non con l'ultimo in movimento.

## Fase 3: filtro sequenziale (punti 2 e 4, in parte 3)

È il cambiamento più grande. L'idea chiave: nell'indice C il campione di riferimento si cancella nel modulo, quindi

```
C = |Σ_k exp(j (φ_mis,k − φ_prev,k))| / N
```

Ogni particella tiene per ogni tag solo una somma complessa e un conteggio, senza storie, senza reset e senza finestre fisse.

- **[rfid_tag_phase.h](../include/rfid_amcl/rfid_tag_phase.h)**: `RfidTagPhase` sostituita da `TagReading {index, phase}`.
- **`RfidTagsInfo`** ([rfid_tags_info.h](../include/rfid_amcl/rfid_tags_info.h)): tag indicizzati con un intero (`getTagIndex(id)`, `getTag(i)`, `size()`), così le particelle usano un `vector` e non una mappa con chiave stringa. Contiene anche il modello di fase (λ, braccio dell'antenna).
- **`Particle`** ([particle.h](../include/rfid_amcl/particle.h), [particle.cpp](../src/rfid_amcl/particle.cpp)), riscritta:
  - stato: `x, y, yaw`, `logWeight` e `std::vector<TagPhaseState> tags`, dove ogni `TagPhaseState` contiene `S` (complesso), `W` (campioni) e `lastArc` (distanza percorsa all'ultima lettura);
  - `integrate()` aggiorna la storia di ogni tag letto e restituisce l'incremento di log-peso:
    - **oblio**: `S` e `W` si moltiplicano per `exp(−Δs / memory_length)`, dove Δs è la distanza percorsa da quella lettura. Una lettura mancata non azzera più nulla;
    - **incremento**: nella versione finale (Fase 4) è `log I0(κ|S_nuovo|) − log I0(κ|S_vecchio|) − κ`, cioè la verosimiglianza marginale con rumore di von Mises e offset φ₀ ignoto. Per storie lunghe vale circa `κ(cos e − 1)`; sommato su una storia dà circa `κ·W·(C − 1)`. Il peso è quindi esponenziale in C, non lineare come prima;
  - `tagC()` e `meanC()` restano per visualizzazione e log;
  - `distanceFromTag()` calcola la distanza 3D dal centro di fase dell'antenna.
- **`ParticleFilter`** ([particle_filter.h](../include/rfid_amcl/particle_filter.h), [particle_filter.cpp](../src/rfid_amcl/particle_filter.cpp)), riscritto:
  - tutti i parametri sono nella struct `ParticleFilterConfig`; `init(config, tagsInfo)` sostituisce la vecchia firma a 9 argomenti;
  - **`odomUpdate()` → `moveParticles()`**: rumore di processo per particella, con varianza proporzionale allo spostamento (`alpha1..4`, per metro o per radiante, quindi indipendente dalla frequenza dell'odometria);
  - **`rfidUpdate()`**: aggiunge l'incremento di ogni particella al suo `logWeight` (normalizzato con il massimo a 0) e ricampiona solo se Neff < `resample_neff_ratio`·N;
  - **`resample()`**: sistematico, ma **copia l'intera particella con la sua storia**, quindi le migliori non vengono mai distrutte. Prima conta le celle occupate (0,1 m × 0,1 m × 10°), poi sceglie N con la formula KLD (`kld_err`, `kld_z`), tra `min_particles` e `max_particles`;
  - **`computeEstimate()`**, chiamata da `getBestParticlePose()`: raggruppa le celle occupate adiacenti in cluster, sceglie quello di peso totale massimo e calcola media pesata e covarianza (x, y, yaw). Sostituisce la media del 10% migliore. Prima di ogni lettura i pesi sono uniformi, quindi la stima è la media della nuvola e si muove con l'odometria: niente più stima congelata dopo il ricampionamento;
  - `getStats()` fornisce N, Neff, C della particella migliore, κ, numero di cluster e di ricampionamenti per il log del nodo.
- **`RfidAmclNode`** ([rfid_amcl_node.cpp](../src/rfid_amcl/rfid_amcl_node.cpp)):
  - legge i parametri nella config;
  - pubblica la covarianza in `/odom/filtered`;
  - scrive ogni 2 s una riga di log `N=… Neff=… bestC=… kappa=… clusters=… resamples=…`;
  - le frecce delle particelle sono più sottili, e quella verde è la particella di peso massimo.
- **Build**:
  - [CMakeLists.txt](../CMakeLists.txt): filtro in una libreria statica `rfid_amcl_filter`, usata dal nodo e dai test; aggiunti `-Wall -Wextra` e il target gtest;
  - [package.xml](../package.xml): aggiunto `ament_cmake_gtest`;
  - test in [test_particle_filter.cpp](../test/test_particle_filter.cpp).

## Fase 4: convergenza da posa sbagliata (punto 1)

- **`start(PoseWithCovariance)`**: la nuvola iniziale usa le deviazioni standard della covarianza di `/initialpose`, mai sotto `init_sigma_*`, e parte con `max_particles`. Con `use_initial_pose_covariance: false` usa solo `init_sigma_*`.
- **Verosimiglianza esatta con `logBesselI0()`**: con la formula precedente una particella senza storia non pagava nulla alla prima lettura, quindi le particelle iniettate risultavano buone quanto quelle giuste e sparpagliavano la nuvola. Ora la prima lettura costa `log I0(κ) − κ` (circa −2,1) a tutte.
- **`effectiveKappa()`** (`adaptive_kappa`), aggiunta rispetto al piano: finché la nuvola è larga, nessuna particella sta esattamente sul vero, quindi a σ_fase aggiungo l'errore dovuto alla spaziatura tra particelle. κ va da circa 0,6 a nuvola larga fino a 11 a convergenza.
- **`kappa_warmup_distance`** (2 m): κ cresce linearmente nei primi metri, perché i primi ricampionamenti, decisi su storie corte, bloccavano la nuvola su un ciclo di fase sbagliato.
- **Iniezione nel raggio attorno alla stima**:
  - codice: `updateRecovery()` (medie lenta e veloce della verosimiglianza, solo su tag con storia) e `randomParticleNearEstimate()`;
  - parametri: `injection_radius`, `injection_yaw_sigma`, `recovery_alpha_*`, `max_injection_ratio`;
  - **disattivata di default** (`max_injection_ratio: 0`): in tutte le prove peggiorava i risultati, con salti di 1-2,5 m, perché la verosimiglianza media dipende più dall'allargamento della nuvola che dall'essere persi.
- **`resample_min_distance`**: c'è, ma di default è 0, perché nelle prove non ha portato benefici.
- **YAML**: `antenna_z: 0.056`. Il plugin misura dall'origine del modello (`base_footprint`, a 5,6 cm da terra); con questo valore l'errore da posa giusta scende da 2,4 a 1,0 cm.

## Fase 5: uscita continua (punti 3 e 4)

- **[pose_utils.h](../include/rfid_amcl/pose_utils.h)**, nuovo: `Pose2D`, `compose`, `inverse`, `wrapAngle`, `yawFromQuaternion`, `applyLocalDelta`, conversioni da e verso i messaggi.
- **`OutputSmoother`** ([output_smoother.h](../include/rfid_amcl/output_smoother.h), [output_smoother.cpp](../src/rfid_amcl/output_smoother.cpp)), nuova. Tiene il map→odom pubblicato e lo avvicina all'obiettivo:
  - il movimento del robot arriva dall'odometria; la correzione è limitata a `max_correction_lin` e `max_correction_ang` ed è nulla da fermo;
  - la correzione è calcolata **sul robot**, non attorno all'origine di `odom`. Altrimenti una correzione di yaw farebbe saltare il robot in proporzione alla sua distanza da quell'origine;
  - "snap": se lo scarto supera `snap_distance` e la stima è sicura (deviazione standard < `snap_max_std`), il salto è immediato.
- **`BaseMotionModel` / `ParticleFilter`**: espongono la posa odometrica a cui sono state portate le particelle (`getOdomAtEstimate()`) e l'ultimo `/odom` (`getLastOdom()`).
- **`RfidAmclNode::step()`**:
  - pubblica il map→odom del smoother;
  - `/odom/filtered` = map→odom · ultimo `/odom`, con il timestamp dell'odometria, il twist dell'odometria e la covarianza;
  - **niente più tf listener**: l'odom→base viene dal messaggio `/odom`;
  - il timer usa il clock del nodo, quindi segue il tempo simulato;
  - `smooth_output: false` pubblica la stima grezza, utile per i confronti.

## Come scorre un messaggio ora

- **`/odom` (50 Hz)**: `DifferentialMotionModel` decide se il robot è fermo; se si muove, `moveParticles()` applica l'incremento con il rumore di processo.
- **`/rfid/tag_array` (10 Hz)**: `validPhase()` (non fermo, timestamp vicino all'ultimo `/odom`) → calcolo di κ → `Particle::integrate()` per ogni particella → se Neff è basso, `resample()` con KLD.
- **Timer (10 Hz)**: `computeEstimate()` (cluster più pesante) → `OutputSmoother` → tf map→odom e `/odom/filtered`.

## Parametri: dai vecchi ai nuovi

| Vecchio | Nuovo |
|---|---|
| `covx`, `covy`, `cova` | `init_sigma_xy`, `init_sigma_yaw` (minimo della nuvola iniziale), più `use_initial_pose_covariance` |
| `distance_threshold` | `memory_length`: non c'è più un reset a soglia, è la distanza su cui la storia sbiadisce |
| `min_particles`, `max_particles` | stesso significato, ma ora N varia davvero (300-3000) |

Tutti i nuovi parametri sono nel [file YAML](../params/rfid_localization_params.yaml), ciascuno con un commento.

## Uso con RViz

Topic, tipi e frame non sono cambiati, quindi la configurazione RViz di prima funziona:

| Topic | Direzione | Tipo |
|---|---|---|
| `/odom` | ingresso | `nav_msgs/Odometry` |
| `/rfid/tag_array` | ingresso | `rfid_msgs/TagArray` |
| `/initialpose` | ingresso | `geometry_msgs/PoseWithCovarianceStamped` |
| `/rfid_amcl/particles` | uscita | `visualization_msgs/MarkerArray` |
| `/odom/filtered` | uscita | `nav_msgs/Odometry` |
| tf `map → odom` | uscita | |

Il launch `rfid_localization_auto.launch.py` è invariato.

Cosa noterai di diverso:

- **Prima di `/initialpose` il nodo non pubblica nulla**, nemmeno il tf map→odom. Con frame fisso `map`, il modello del robot appare solo dopo il "2D Pose Estimate". Il vecchio codice pubblicava un map→odom a caso anche prima.
- **Nuvola iniziale larga**: il "2D Pose Estimate" di RViz manda σ = 0,5 m, che ora viene usata. Vedrai circa 3000 frecce che si stringono dopo il primo metro, fino a 300. Se la posa che dai è precisa e vuoi la massima accuratezza, metti `use_initial_pose_covariance: false`.
- **Peso in RViz**: con `debug: true` pubblica fino a 3000 marker a 10 Hz. Se RViz rallenta, metti `debug: false`.
- **Movimento più fluido**: la posa in mappa segue l'odometria e si corregge al massimo a 0,1 m/s. Dopo l'inizializzazione può quindi impiegare qualche secondo per raggiungere la stima, salvo lo snap.

## Cosa resta aperto

- **Errore iniziale di 2 m**: non è risolto, e la convergenza resta non garantibile in assoluto. Con la nuvola larga resta un errore di 5-15 cm. In parte è osservabilità: andando dritto verso un tag la posizione lungo la traiettoria si vede poco. Il rumore di processo `alpha3` la fa vagare, e i risultati cambiano parecchio tra un seed e l'altro.
- **Iniezione**: per renderla utile serve un indicatore di "filtro perso" migliore. È il prossimo passo naturale per il punto 1.
- **Snap a 2 m**: in quella prova lo snap è scattato verso un cluster sicuro ma sbagliato. `snap_max_std` va tarato.
- **Dati sporchi**: non li ho ancora provati. Prima vanno alzati gli `alpha` per l'odometria da encoder e `phase_sigma` per il rumore di fase reale.
- **Fase 6**: compensazione della latenza, λ per canale, aggiornamento di `docs/index.html`. Non l'ho fatta; nel simulatore la latenza RFID-odometria è di 1 ms, quindi lì non serve.
