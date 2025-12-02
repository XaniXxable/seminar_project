import requests
import json
import time
from typing import List, Tuple

# --- 1. Data Fetching and Storage Class ---

class RouteData:
    """
    A class to fetch, store, and manage the geographical coordinates 
    (the 'polyline') of a routing API response.
    """
    def __init__(self, start_coords: Tuple[float, float], end_coords: Tuple[float, float]):
        self.start_coords = start_coords
        self.end_coords = end_coords
        # Stores coordinates as standard Python list: [[lat1, lon1], [lat2, lon2], ...]
        self.coordinates: List[List[float]] = [] 

    def fetch_route(self, api_key: str):
        """
        Fetches a foot-walking route using the corrected ORS Directions API profile.
        """
        if not api_key:
            print("❌ API Key is missing. Using mock data.")
            self._use_mock_data()
            return

        print(f"🌍 Fetching **foot-walking** route...")

        # ORS requires [longitude, latitude] order!
        start_lon_lat = [self.start_coords[1], self.start_coords[0]]
        end_lon_lat = [self.end_coords[1], self.end_coords[0]]

        # CORRECTED URL using the 'foot-walking' profile
        BASE_URL = "https://api.openrouteservice.org/v2/directions/foot-hiking/geojson"
        
        headers = {
            'Authorization': api_key,
            'Content-Type': 'application/json'
        }
        
        data = {
            # The coordinates array can handle more than two points (like your cURL example)
            "coordinates": [start_lon_lat, end_lon_lat] 
        }
        print(data)
        try:
            response = requests.post(BASE_URL, headers=headers, json=data)
            response.raise_for_status() # Will now raise an error on 4xx/5xx responses
            result = response.json()

            if 'features' in result and result['features']:
                raw_coords = result['features'][0]['geometry']['coordinates']
                # Swap back to [lat, lon] for internal storage
                self.coordinates = [[lat, lon] for lon, lat in raw_coords]
                print(f"✅ Route fetched successfully with {len(self.coordinates)} points.")
            else:
                print("❌ Error: Route could not be found.")

        except requests.exceptions.HTTPError as e:
            print(f"❌ HTTP Error: Check your API Key and coordinates. Status: {e.response.status_code}")
            self.coordinates = []
        except requests.exceptions.RequestException as e:
            print(f"❌ Network Error: {e}")
            self.coordinates = []
            
    def _use_mock_data(self):
        """Fallback to mock data if API call fails or key is missing."""
        print("➡️ Falling back to mock data for demonstration.")
        self.coordinates = [
            [48.8584, 2.2945], [48.8590, 2.2960], [48.8601, 2.3005], 
            [48.8611, 2.3050], [48.8622, 2.3095], [48.8631, 2.3140]
        ]

    def save_route_to_file(self, filename: str):
        """Saves the fetched coordinates to a JSON file."""
        if not self.coordinates:
            print("🛑 Cannot save. Coordinate list is empty.")
            return

        data_to_save = {
            "route_start": self.start_coords,
            "route_end": self.end_coords,
            "coordinates": self.coordinates
        }
        
        with open(filename, 'w') as f:
            json.dump(data_to_save, f, indent=4)
        
        print(f"💾 Route data successfully saved to {filename}")

    def get_path_points(self) -> List[List[float]]:
        """Returns the stored list of coordinates."""
        return self.coordinates

# --- 2. Simulation Function (retained from previous request) ---

def simulate_robot_movement(route_data: RouteData, points_per_second: float):
    """
    Simulates a robot moving along the stored route at a set speed.
    """
    path = route_data.get_path_points()
    if not path:
        print("🛑 Cannot simulate. Route path is empty.")
        return

    delay_seconds = 1.0 / points_per_second
    
    print("\n🚀 Starting Movement Simulation...")
    print(f"Speed: {points_per_second} points/second (Delay: {delay_seconds:.2f}s per point)")
    print("-" * 35)

    for i, (lat, lon) in enumerate(path):
        current_time = time.strftime("%H:%M:%S")
        
        # 🎯 CORE OUTPUT: Current coordinate
        print(f"[{current_time}] Step {i+1}/{len(path)}: Current Coords: ({lat:.6f}, {lon:.6f})")
        
        if i < len(path) - 1:
            time.sleep(delay_seconds)
            
    print("-" * 35)
    print("🏁 Simulation Complete.")

# --- 3. Main Execution ---

if __name__ == "__main__":
    # --- Configuration ---
    # 1. Insert your ORS API Key here
    YOUR_ORS_API_KEY = "eyJvcmciOiI1YjNjZTM1OTc4NTExMTAwMDFjZjYyNDgiLCJpZCI6ImZmMjhmY2VkYzBjNDQ5YzY5NzM1Mzg3YmY1Mjc5NzMwIiwiaCI6Im11cm11cjY0In0="
    
    START_COORDS = (47.05854233380301, 15.460568368517247)
    END_COORDS = (47.07279266259602, 15.416462995549148)
    
    OUTPUT_FILENAME = "walking_route_data.json"
    SIMULATION_SPEED = 2.0  # 2 coordinate updates per second

    # 1. Initialize and Fetch Data (for walking)
    robot_route = RouteData(start_coords=START_COORDS, end_coords=END_COORDS)
    robot_route.fetch_route(api_key=YOUR_ORS_API_KEY) 
    
    # 2. Save the Fetched Data to a File
    robot_route.save_route_to_file(OUTPUT_FILENAME)

    # 3. Run Simulation
    # simulate_robot_movement(robot_route, points_per_second=SIMULATION_SPEED)