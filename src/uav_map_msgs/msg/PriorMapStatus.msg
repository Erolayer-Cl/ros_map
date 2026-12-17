# Estado del mapa previo publicado por uav_wall_mapping/mapper_node en /map/prior.
#
# La misión de ruta lo usa para decidir si el mapa coincide con lo que ve el
# dron después del giro de 360° (docs/mapa-y-ruta.md). NaN = "todavía no sé".

std_msgs/Header header
string name                 # vacío = sin mapa previo
bool loaded                 # true cuando ya se ancló al despegue
float32 agreement           # fracción de impactos vivos junto a una pared del previo
uint32 hits                 # impactos usados para la concordancia
float32 anchor_n            # despegue actual en NED (m)
float32 anchor_e
float32 loaded_n            # dónde estaba el dron al cargarlo (NED, m). Distinto
float32 loaded_e            # del ancla si el mapa es de esta misma sesión
float32 offset_m            # corrimiento estimado del mapa (m)
float32 offset_yaw_deg      # giro estimado del mapa (grados)
