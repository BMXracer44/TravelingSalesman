import tkinter as tk
from tkinter import ttk, scrolledtext, messagebox
import threading
import queue
import configparser
import os
import math
import concurrent.futures
import time
import sys

# --- Required Libraries ---
import googlemaps
from ortools.constraint_solver import routing_enums_pb2
from ortools.constraint_solver import pywrapcp

# (The backend logic functions are unchanged)
def fetch_matrix_chunk(origins_chunk, destinations, gmaps_client):
    try:
        matrix = gmaps_client.distance_matrix(origins=origins_chunk, destinations=destinations, mode="driving", departure_time="now")
        return matrix
    except Exception as e:
        raise e

def create_duration_matrix_threaded(addresses, gmaps_client):
    API_CHUNK_SIZE = 25
    num_addresses = len(addresses)
    duration_matrix = [[0] * num_addresses for _ in range(num_addresses)]
    address_chunks = [addresses[i:i + API_CHUNK_SIZE] for i in range(0, num_addresses, API_CHUNK_SIZE)]
    with concurrent.futures.ThreadPoolExecutor(max_workers=10) as executor:
        future_to_chunk_index = {executor.submit(fetch_matrix_chunk, chunk, addresses, gmaps_client): i for i, chunk in enumerate(address_chunks)}
        for future in concurrent.futures.as_completed(future_to_chunk_index):
            chunk_index = future_to_chunk_index[future]
            try:
                matrix_response = future.result()
                if matrix_response:
                    for i, row in enumerate(matrix_response['rows']):
                        origin_index = chunk_index * API_CHUNK_SIZE + i
                        for j, element in enumerate(row['elements']):
                            if element['status'] == 'OK':
                                duration_matrix[origin_index][j] = element['duration']['value']
                            else:
                                duration_matrix[origin_index][j] = sys.maxsize
            except Exception as exc:
                raise exc
    return duration_matrix

def solve_tsp(duration_matrix):
    manager = pywrapcp.RoutingIndexManager(len(duration_matrix), 1, 0)
    routing = pywrapcp.RoutingModel(manager)
    def duration_callback(from_index, to_index):
        from_node = manager.IndexToNode(from_index)
        to_node = manager.IndexToNode(to_index)
        return duration_matrix[from_node][to_node]
    transit_callback_index = routing.RegisterTransitCallback(duration_callback)
    routing.SetArcCostEvaluatorOfAllVehicles(transit_callback_index)
    search_parameters = pywrapcp.DefaultRoutingSearchParameters()
    search_parameters.first_solution_strategy = (routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC)
    search_parameters.time_limit.FromSeconds(30)
    solution = routing.SolveWithParameters(search_parameters)
    if solution:
        return solution, manager, routing
    else:
        return None, None, None

def get_solution_text(addresses, manager, routing, solution):
    output = []
    total_duration = solution.ObjectiveValue()
    if total_duration >= sys.maxsize:
        return "No feasible route found. Some locations might be unreachable."
    index = routing.Start(0)
    route_number = 1
    while not routing.IsEnd(index):
        node_index = manager.IndexToNode(index)
        previous_index = index
        index = solution.Value(routing.NextVar(index))
        to_node_index = manager.IndexToNode(index)
        leg_duration = routing.GetArcCostForVehicle(previous_index, index, 0)
        output.append(f"  {route_number}. From '{addresses[node_index]}' to '{addresses[to_node_index]}' ({math.ceil(leg_duration / 60)} mins)")
        route_number += 1
    hours = total_duration // 3600
    minutes = (total_duration % 3600) // 60
    output.append(f"\nTotal Trip Duration: {hours} hours, {minutes} minutes")
    return "\n".join(output)

# (The GUI class and helper functions)
CONFIG_FILE = 'config.ini'
def save_api_key(api_key):
    config = configparser.ConfigParser()
    config['DEFAULT'] = {'APIKey': api_key}
    with open(CONFIG_FILE, 'w') as configfile:
        config.write(configfile)
def load_api_key():
    if os.path.exists(CONFIG_FILE):
        config = configparser.ConfigParser()
        config.read(CONFIG_FILE)
        return config['DEFAULT'].get('APIKey', '')
    return ''

class TspApp:
    def __init__(self, root):
        self.root = root
        self.root.title("TSP Route Finder")
        self.root.geometry("750x700")
        self.create_widgets()
        self.api_key_entry.insert(0, load_api_key())
        self.queue = queue.Queue()
        self.root.after(100, self.process_queue)

    def create_widgets(self):
        # (This section is unchanged)
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(3, weight=1)
        input_frame = ttk.LabelFrame(self.root, text="Configuration", padding="10")
        input_frame.grid(row=0, column=0, padx=10, pady=5, sticky=tk.EW)
        input_frame.columnconfigure(1, weight=1)
        ttk.Label(input_frame, text="Google Maps API Key:").grid(row=0, column=1, sticky=tk.W, padx=5, pady=5)
        self.api_key_entry = ttk.Entry(input_frame)
        self.api_key_entry.grid(row=1, column=1, sticky=tk.EW, padx=5, pady=(0, 10))
        address_frame = ttk.LabelFrame(self.root, text="Locations", padding="10")
        address_frame.grid(row=1, column=0, padx=10, pady=5, sticky=tk.NSEW)
        address_frame.rowconfigure(1, weight=1)
        address_frame.columnconfigure(0, weight=1)
        ttk.Label(address_frame, text="Enter addresses or place names (one per line):").grid(row=0, column=0, sticky=tk.W)
        self.address_input = scrolledtext.ScrolledText(address_frame, wrap=tk.WORD, height=10)
        self.address_input.grid(row=1, column=0, sticky=tk.NSEW)
        self.address_input.insert("1.0", "Milwaukee, WI\nWisconsin Dells, WI\nFranklin, WI")
        control_frame = ttk.Frame(self.root)
        control_frame.grid(row=2, column=0, padx=10, pady=10)
        self.run_button = ttk.Button(control_frame, text="Find Optimal Route", command=self.start_tsp_process)
        self.run_button.pack()
        output_frame = ttk.LabelFrame(self.root, text="Results", padding="10")
        output_frame.grid(row=3, column=0, padx=10, pady=5, sticky=tk.NSEW)
        output_frame.rowconfigure(0, weight=1)
        output_frame.columnconfigure(0, weight=1)
        self.output_text = scrolledtext.ScrolledText(output_frame, wrap=tk.WORD, state=tk.DISABLED)
        self.output_text.grid(row=0, column=0, sticky=tk.NSEW)
        self.status_var = tk.StringVar()
        self.status_var.set("Ready")
        status_bar = ttk.Label(self.root, textvariable=self.status_var, relief=tk.SUNKEN, anchor=tk.W, padding="2 5")
        status_bar.grid(row=4, column=0, sticky=tk.EW)

    def log_message(self, message):
        self.output_text.config(state=tk.NORMAL)
        self.output_text.insert(tk.END, message + "\n")
        self.output_text.see(tk.END)
        self.output_text.config(state=tk.DISABLED)

    def process_queue(self):
        try:
            message_type, data = self.queue.get_nowait()
            if message_type == "log": self.log_message(data)
            elif message_type == "status": self.status_var.set(data)
            elif message_type == "done":
                self.run_button.config(state=tk.NORMAL)
                self.status_var.set("Done!")
                messagebox.showinfo("Success", "Optimal route found!")
            elif message_type == "error":
                 self.run_button.config(state=tk.NORMAL)
                 self.status_var.set("Error!")
                 messagebox.showerror("Error", data)
        except queue.Empty:
            pass
        finally:
            self.root.after(100, self.process_queue)

    def start_tsp_process(self):
        # (This section is unchanged)
        api_key = self.api_key_entry.get().strip()
        if not api_key:
            messagebox.showerror("Input Error", "API Key cannot be empty.")
            return
        address_text = self.address_input.get("1.0", tk.END).strip()
        addresses = [line.strip() for line in address_text.split('\n') if line.strip()]
        if len(addresses) < 2:
            messagebox.showerror("Input Error", "Please enter at least two valid addresses.")
            return
        save_api_key(api_key)
        self.output_text.config(state=tk.NORMAL)
        self.output_text.delete('1.0', tk.END)
        self.output_text.config(state=tk.DISABLED)
        self.run_button.config(state=tk.DISABLED)
        threading.Thread(target=self.run_tsp_logic, args=(api_key, addresses), daemon=True).start()

    def run_tsp_logic(self, api_key, addresses):
        try:
            self.queue.put(("status", f"Processing {len(addresses)} addresses..."))
            address_log = "\n".join([f"  {i}: {addr}" for i, addr in enumerate(addresses)])
            self.queue.put(("log", "Input Locations (Depot is #0):\n" + address_log))
            self.queue.put(("status", "Building duration matrix via Google Maps API... (This may take a while)"))
            gmaps_client = googlemaps.Client(key=api_key)
            duration_matrix = create_duration_matrix_threaded(addresses, gmaps_client)
            if not any(any(row) for row in duration_matrix):
                raise Exception("Failed to build duration matrix. Check API key and network.")

            # ### NEW DEBUGGING CODE ###
            # This will print the raw data matrix to the results box.
            self.queue.put(("log", "\n--- DURATION MATRIX (in seconds) ---"))
            self.queue.put(("log", "This shows travel time from location 'i' to location 'j'"))
            self.queue.put(("log", "e.g., Row 0, Column 1 is time from MKE (0) to Dells (1)"))
            for i, row in enumerate(duration_matrix):
                self.queue.put(("log", f"  Row {i}: {row}"))
            self.queue.put(("log", "--------------------------------------"))
            # ### END DEBUGGING CODE ###
            
            self.queue.put(("status", "Solving the TSP..."))
            solution, manager, routing = solve_tsp(duration_matrix)

            if solution:
                self.queue.put(("log", "\n--- Optimal Route (Starting from Depot) ---"))
                route_output = get_solution_text(addresses, manager, routing, solution)
                self.queue.put(("log", route_output))
                self.queue.put(("done", None))
            else:
                raise Exception("Solver could not find a solution. Ensure all locations are valid and routable.")
                
        except Exception as e:
            self.queue.put(("error", str(e)))

if __name__ == "__main__":
    root = tk.Tk()
    app = TspApp(root)
    root.mainloop()