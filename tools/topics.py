"""Table des noms de topics des repos de mission Zenith."""

# Un nom de topic s'écrit ici et nulle part ailleurs.
# Le deuxième segment décide seul de ce qui traverse la radio.
# On ajoute une ligne par PR dans ce repo.

EXTERNAL = '/aeac/external'   # traverse la radio (Zenoh)
INTERNAL = '/aeac/internal'   # reste sur la machine
GCS = '/aeac/gcs'             # reste au sol : nodes du portable et interface de la GCS

# --- Externes : vus par le sol ---
GCS_HEARTBEAT = f'{EXTERNAL}/gcs/heartbeat'
DRONE_HEALTH = f'{EXTERNAL}/drone/health'
DEMO_STATE = f'{EXTERNAL}/demo/state'
MISSION_GO = f'{EXTERNAL}/mission/go'   # le GO du sol (nav_stack init)
PAYLOAD_SET_STATE = f'{EXTERNAL}/payload/set_state'   # service ServoState, un servo à un PWM (remote_control_interface)

# --- Internes : drone seulement ---
LINK_OK = f'{INTERNAL}/link_ok'
TAKEOFF_COMPLETED = f'{INTERNAL}/mission/takeoff_completed'   # Bool, fin du décollage (nav_stack)
CONVERT_GPS_TO_LOCAL = f'{INTERNAL}/convert/gps_to_local'     # service ConvertGpsToLocal (nav_stack)
LAPS_COMPLETED = f'{INTERNAL}/mission/laps_completed'         # Bool latched, fin des tours de la Tâche 1 (laps_nav) -> state_machine_t1
TRAFFIC = f'{INTERNAL}/comp/traffic'                          # TrafficArray, le trafic du serveur de compétition à 1 Hz (comp_client) -> guidance
COMP_STATUS = f'{EXTERNAL}/comp/status'                       # CompStatus, état du client du serveur de compétition (hexa_ws comp_client), à chaque paquet envoyé
COMP_TELEMETRY_ACK = f'{EXTERNAL}/comp/telemetry_ack'         # CompTelemetryAck, accusé du serveur : insideBoundary, tooCloseToTraffic (hexa_ws comp_client)
COMP_INFRACTION = f'{EXTERNAL}/comp/infraction'               # CompInfraction, totaux d'infractions et score du serveur (hexa_ws comp_client)
DRIVE_SUBMIT = f'{EXTERNAL}/drive/submit'                     # DriveSubmit, valider ou remettre un fichier de la Phase 2 sur le Google Drive de l'équipe (drive_uploader)
DRIVE_STATUS = f'{EXTERNAL}/drive/status'                     # DriveStatus, réponse de drive_uploader à chaque étape d'une demande

# --- Navigation de la Tâche 1 (aeac-2027, context_research/architecure/Task-1/guidance.md) ---
NAV_MODE = f'{INTERNAL}/nav/mode'                             # NavMode latched, mode de navigation actif (state_machine_t1) -> nodes de mode, guidance
NAV_COMPLETED = f'{INTERNAL}/mission/nav_completed'           # NavMode latched, fin d'un mode de navigation -> state_machine_t1
RC_NAV_MODE = f'{INTERNAL}/rc/nav_mode'                       # NavMode latched, mode de navigation demandé par la manette (remote_control_interface) -> state_machine_t1, ui_feed
NAV_NOTE = f'{INTERNAL}/nav/note'                             # String latched, pourquoi le mode demandé à la manette n'est pas le mode actif, '' sinon (state_machine_t1) -> ui_feed
NAV_INTENT = f'{INTERNAL}/nav/intent'                         # NavIntent latched, chemin à suivre, une fois par chemin (laps_nav, search_nav, return_nav, goto_nav) -> guidance
GOTO_REQUEST = f'{EXTERNAL}/nav/goto_request'                 # GotoRequest datée, jamais latched, un message par appui : « va là », envoie le drone au point visé (UI, bouton de la manette) -> gimbal_ping ; avec cancel, arrête le trajet -> goto_nav
GOTO_TARGET = f'{INTERNAL}/nav/goto_target'                   # GimbalPing, jamais latched, le point visé au moment d'un « va là », stamp = celui de la demande (gimbal_ping) -> goto_nav
GOTO_MODE_REQUEST = f'{INTERNAL}/nav/goto_mode_request'       # NavMode GOTO daté, jamais latched, demande d'entrer en GOTO (goto_nav) -> state_machine_t1, seule à décider
GOTO_STATUS = f'{EXTERNAL}/nav/goto_status'                   # GotoStatus à 1 Hz et à chaque changement, trajet « va là » et raison d'un refus (goto_nav) -> UI
PILOT_STICKS = f'{INTERNAL}/rc/pilot_sticks'                  # PilotSticks à chaque trame RC, manches du pilote (pilot_nav) -> goto_nav (refus), state_machine_t1 (reprise en main)
LAPS_REFUSAL = f'{INTERNAL}/nav/laps_refusal'                 # String, raison d'un refus de LAPS (laps_nav) -> ui_feed (phase de MISSION_STATUS, 10 s)
LAPS_NOTE = f'{INTERNAL}/nav/laps_note'                       # String latched, tours ralentis ou impossibles (vérifiés au sol dès le home connu, puis à l'entrée en LAPS), '' sinon (laps_nav) -> ui_feed (nav_note de MISSION_STATUS)
SKIP_LAPS = f'{EXTERNAL}/nav/skip_laps'                       # service std_srvs/SetBool, option « Passer les tours » : la prochaine entrée en LAPS va droit à la zone ; simulation seulement (laps_nav, skip_laps_allowed) <- UI
SKIP_LAPS_STATE = f'{EXTERNAL}/nav/skip_laps_state'           # Bool à 1 Hz, l'option telle que laps_nav l'a retenue ; muet si elle n'est pas offerte -> UI
NAV_PILOT_VELOCITY = f'{INTERNAL}/nav/pilot_velocity'         # VelocityIntent à 20 Hz, vitesse demandée par le pilote (pilot_nav) -> guidance
GUIDANCE_STATUS = f'{INTERNAL}/nav/guidance_status'           # GuidanceStatus à 10 Hz (guidance) -> nodes de mode, state_machine_t1
GUIDANCE_SUMMARY = f'{EXTERNAL}/nav/guidance_status'          # GuidanceStatus à 1 Hz (guidance) -> UI de la GCS
SEARCH_COMPLETED = f'{INTERNAL}/mission/search_completed'     # Bool latched, fin du survey et des repassages (search_nav) -> state_machine_t1

# --- Interface de la GCS (aeac-2027 workspaces/gcs_ws/gcs_ui, simulés dans src/ros/mock.ts) ---
DRONE_STATUS = f'{EXTERNAL}/drone/status'                     # DroneStatus à 1 Hz, état du drone pour la barre d'état (hexa_ws ui_feed) -> UI
DRONE_POSITION = f'{EXTERNAL}/drone/position'                 # DronePosition à 5 Hz, position du drone pour la carte (hexa_ws ui_feed) -> UI
MISSION_STATUS = f'{EXTERNAL}/mission/status'                 # MissionStatus à 1 Hz, avancement de la mission (hexa_ws ui_feed) -> UI
MISSION_GEOMETRY = f'{EXTERNAL}/mission/geometry'             # MissionGeometry latched, zones et tours du fichier du site (hexa_ws ui_feed) -> UI
TRAFFIC_SUMMARY = f'{EXTERNAL}/comp/traffic'                  # TrafficSummary à 1 Hz, TRAFFIC traduit pour la carte (hexa_ws ui_feed) -> UI
FCU_MESSAGES = f'{EXTERNAL}/drone/fcu_messages'               # mavros_msgs/StatusText latched (les 20 derniers), messages d'ArduPilot recopiés de mavros (hexa_ws ui_feed) -> UI
FLIGHT_SUMMARY = f'{EXTERNAL}/mission/flight_summary'       # String JSON latched, résumé du vol publié à l'atterrissage : durée, temps jusqu'à la zone, batterie, serveur, rapport (hexa_ws ui_feed) -> UI (Bilan du vol)
TASK2_STATUS = f'{EXTERNAL}/task2/status'                     # état des échantillons de la Tâche 2, 1 Hz -> UI
IMAGE_REQUEST = f'{EXTERNAL}/camera/image_request'            # service, une image HD de la caméra du drone -> UI
GCS_CLUSTERS = f'{GCS}/clusters'                              # DeerClusterArray latched, cerfs du drone avec les décisions de l'opérateur (deer_review) -> UI, report_builder
GCS_REPORT_PREVIEW = f'{GCS}/report/preview'                  # String latched, le rapport de la Tâche 1 qui compte : le dernier remis, sinon le brouillon (report_builder) -> bilan de la sim
GCS_REPORT_STATUS = f'{GCS}/report/status'                    # ReportStatus latched, rapport de la Tâche 1 : texte, validation, remise (report_builder) -> UI
GCS_TRACK = f'{GCS}/track'                                    # trajet du tracker de la Tâche 2 -> UI
GCS_REVIEW_DEER = f'{GCS}/deer/review'                        # service ReviewDeer, l'opérateur confirme, rejette ou étiquette un cerf (deer_review)
GCS_EDIT_REPORT = f'{GCS}/report/edit'                        # service EditReport, anomalies, texte modifié et remise du rapport de la Tâche 1 (report_builder)
GCS_SUBMIT_TRACK = f'{GCS}/track/submit'                      # service, envoi du CSV du suivi de la Tâche 2

# --- Gimbal D-80AI (mount ArduPilot, MNT1_TYPE=9 + lua/mount-xf-d80-driver.lua ; hexa_ws gimbal_driver) ---
GIMBAL_RC_IN = f'{INTERNAL}/gimbal/rc_in'                     # RCIn, canaux de la manette du caméraman (rc_receiver)
GIMBAL_CMD = f'{INTERNAL}/gimbal/cmd'                         # GimbalCommand, vitesses + action (gimbal_rc_interface) -> gimbal_mavros
GIMBAL_GCS_CMD = f'{EXTERNAL}/gimbal/gcs_cmd'                 # GimbalCommand à 10 Hz tant qu'une touche est tenue, de l'écran vidéo de l'UI -> gimbal_mavros ; la manette (GIMBAL_CMD) reste prioritaire
GIMBAL_GCS_TARGET = f'{EXTERNAL}/gimbal/gcs_target'           # GimbalTarget à 10 Hz -> gimbal_target (chaîne GIMBAL=target, plus lancée par défaut) : vitesses voulues (rate_mode), ou cible absolue (c), ou neutre
GIMBAL_GCS_CAMERA = f'{EXTERNAL}/gimbal/gcs_camera'           # UInt32MultiArray à 10 Hz -> gimbal_target (chaîne GIMBAL=target) : compteurs [zoom avant, zoom arrière, mise au point], un appui = +1
GIMBAL_STATE = f'{EXTERNAL}/gimbal/state'                     # GimbalState à 20 Hz (daté de la mesure), angles mesurés par la GCU (attitude_status de mavros) et radio de la manette perdue (gimbal_mavros, ou gimbal_target) -> sol
GIMBAL_PING_REQUEST = f'{EXTERNAL}/gimbal/ping_request'       # String, un message par appui : « épingle le point visé », texte = étiquette (UI, bouton de la manette) -> gimbal_ping
GIMBAL_PING = f'{EXTERNAL}/gimbal/ping'                       # GimbalPing, une réponse par demande : point au sol visé par le centre de l'image (hexa_ws gimbal_ping) -> carte de l'UI, clavier

# --- Vision Tâche 1, recensement des cerfs (aeac-2027 workspaces/vision_ws/src/deer_survey) ---
CAMERA_IMAGE = f'{INTERNAL}/camera/image'                     # sensor_msgs/Image bgr8, le flux de la D-80 décodé, publié seulement s'il y a un abonné (vision_ws camera_driver/camera_node.py, nom écrit en littéral) -> deer_detector
VISION_DETECTIONS = f'{INTERNAL}/vision/detections'           # vision_msgs/Detection2DArray, cerfs détectés par image, stamp = capture (vision_ws vision_analysis deer_detector) -> world_projection
VISION_CAMERA_INFO = f'{INTERNAL}/vision/camera_info'         # sensor_msgs/CameraInfo, intrinsèques de la D-80 à la taille de l'image reçue (deer_detector) -> world_projection
DEER_POINTS = f'{INTERNAL}/deer/points'                       # PointStamped, une détection projetée au sol, stamp = image (world_projection) -> filtering
DEER_CENTROIDS = f'{INTERNAL}/deer/centroids'                 # PoseArray à 1 Hz, un point par cerf dans la zone de recherche (filtering) -> clustering
DEER_CENTROIDS_FINAL = f'{INTERNAL}/deer/centroids_final'     # PoseArray latched, résultat figé en fin de vol (filtering) -> clustering
DEER_REPORT = f'{EXTERNAL}/deer/report'                       # String latched, phrase du rapport « N deer total in clusters of ... » (clustering) -> sol
DEER_CLUSTERS = f'{EXTERNAL}/deer/clusters'                   # DeerClusterArray latched, cerfs de DEER_CENTROIDS en lat/lon, numéros stables, grappes à 10 m (vision_analysis deer_feed) -> deer_review (sol)
VISION_OVERLAY = f'{EXTERNAL}/vision/overlay'                 # DetectionOverlay à 10 Hz au plus, boîtes normalisées de chaque image analysée (deer_detector) -> écran vidéo de l'UI

# --- Simulation seulement (Keen-Kestrel) : jamais une dépendance du code qui vole ---
SIM_BILAN = '/aeac/sim/bilan'                                  # String JSON latched, bilan noté du vol de Tâche 1 (keen-kestrel worlds/aeac-2027/bilan_t1.py) -> UI (lien vers la page du bilan)
