import json
from typing import List, Tuple, Iterator, Dict, Any

# --- 1. Data Fetching and Storage Class (Updated) ---

class RouteData:
    """
    A class to store and manage the geographical coordinates of a route.
    """
    def __init__(self, start_coords: Tuple[float, float] = (0.0, 0.0), 
                 end_coords: Tuple[float, float] = (0.0, 0.0)):
        self.start_coords = start_coords
        self.end_coords = end_coords
        self.coordinates: List[List[float]] = [] 

    def load_route_from_file(self, filename: str) -> bool:
        """Loads route data (start, end, coordinates) from a JSON file."""
        try:
            with open(filename, 'r') as f:
                data: Dict[str, Any] = json.load(f)
            
            self.start_coords = tuple(data.get("route_start", (0.0, 0.0)))
            self.end_coords = tuple(data.get("route_end", (0.0, 0.0)))
            self.coordinates = data.get("coordinates", [])
            
            if self.coordinates:
                print(f"💾 Route data loaded successfully from {filename}.")
                return True
            else:
                print(f"❌ Error: File {filename} loaded, but the 'coordinates' list is empty.")
                return False

        except Exception as e:
            print(f"❌ Error during file loading: {e}")
            return False

    # --- 2. Generator Function (Uses yield) ---

    def get_route_data_generator(self) -> Iterator[Tuple[float, float]]:
        """
        Yields each coordinate as a (latitude, longitude) tuple.
        This saves memory by processing coordinates one at a time.
        """
        if not self.coordinates:
            print("Warning: Cannot yield coordinates; list is empty.")
            return

        for lat, lon in self.coordinates:
            # Yield the current coordinate tuple
            yield (lat, lon)
            
    # --- 3. Traditional Return Function (Alternative) ---
    
    def get_route_data_list(self) -> List[Tuple[float, float]]:
        """
        Returns the entire list of coordinates as (latitude, longitude) tuples.
        This is simpler for standard use cases.
        """
        # Convert the inner list elements [lat, lon] to tuples for consistency
        return [(lat, lon) for lat, lon in self.coordinates]


# --- 4. Example Usage in Another Module (Simulating a Separate File) ---

# Assume this code block is run in a separate file (e.g., 'simulator_main.py')
if __name__ == "__main__":
    
    FILENAME_TO_LOAD = "walking_route_data.json"

    # Instantiate the class
    data_loader = RouteData()
    
    # Load the file
    if data_loader.load_route_from_file(FILENAME_TO_LOAD):
        
        ## Example A: Using the Generator (yield)
        print("\n--- Using the Generator (yield) ---")
        coord_stream = data_loader.get_route_data_generator()
        
        # Iterate over the generated coordinates
        for i, coord in enumerate(coord_stream):
            if i < 3: # Just print the first 3 for brevity
                print(f"Generator Step {i+1}: Lat={coord[0]:.6f}, Lon={coord[1]:.6f}")
        print("...")

        ## Example B: Using the Return List
        print("\n--- Using the Return List ---")
        full_path_list = data_loader.get_route_data_list()
        
        # Get the total number of points and the last point
        total_points = len(full_path_list)
        last_point = full_path_list[-1]
        
        print(f"Total points returned: {total_points}")
        print(f"Last point in list: Lat={last_point[0]:.6f}, Lon={last_point[1]:.6f}")