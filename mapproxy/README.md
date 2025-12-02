# OSM Context & Localization Server (Valhalla)

This project runs a local instance of the **Valhalla Routing Engine** using **OpenStreetMap (OSM)** data.

## Purpose

It is designed for **Context-Based Localization** (Map Matching). It takes noisy, raw GPS coordinates and "snaps" them to the correct road segment to provide:

1.  **Corrected Geometry:** The exact shape of the road (visual "lock-on-road").
2.  **Road Attributes:** Speed limits, lane counts, surface type, and one-way status.
3.  **Context Filtering:** Identifying if a vehicle is likely on a highway vs. a parallel service road based on heading and speed.

---

## Setup & Installation

### Prerequisites
* Docker
* Docker Compose

### 1. Configuration
Ensure your `docker-compose.yml` points to the correct region. By default, it is configured for **Austria**. To change the region, edit the `tile_urls` environment variable inside the compose file:

environment:
  - tile_urls=[https://download.geofabrik.de/europe/austria-latest.osm.pbf](https://download.geofabrik.de/europe/austria-latest.osm.pbf)


### 2. Start the Server
Run the following command to download the map data, build the routing graph, and start the service.
**Note:** The first run will take several minutes to download and compile the map tiles.

```bash
docker-compose up -d
```

### 4. Usage (API)
Since the engine expects a "path" but you may only have a single GPS point, use the "Double-Point" technique (sending the same coordinate twice) to force a snap to the nearest road segment.

**Endpoint**: POST http://localhost:8002/trace_attributes

Example `curl` Request (for 47.059978, 15.460086)
```bash
curl -X POST http://localhost:8002/trace_attributes \
  -H "Content-Type: application/json" \
  -d '{
    "shape": [
      {"lat": 47.059978, "lon": 15.460086},
      {"lat": 47.059978, "lon": 15.460086}
    ],
    "costing": "auto",
    "shape_match": "map_snap",
    "filters": {
      "attributes": [
        "edge.way_id",
        "edge.names",
        "edge.speed",
        "edge.lane_count",
        "edge.surface",
        "shape"
      ],
      "action": "include"
    }
  }'
```

### 5. Response Interpretation

The JSON response provides the "Context" you need to correct your GPS position.

```yaml
{
  "edges": [
    {
      "names": ["Sandgasse"],
      "speed": 30,
      "way_id": 201699704,
      "surface": "paved_smooth",
      "lane_count": 1
    }
  ],
  "shape": "aaiwxA{lrn\\??..." 
}
```