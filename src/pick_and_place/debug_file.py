#!/usr/bin/env python3

import json
import os
import sys

def debug_json_file(filepath):
    """Debug a JSON file to see if it can be read properly."""
    print(f"Checking file: {filepath}")
    
    # Check if file exists
    if not os.path.exists(filepath):
        print(f"ERROR: File does not exist: {filepath}")
        return False
    
    # Check file size
    file_size = os.path.getsize(filepath)
    print(f"File size: {file_size} bytes")
    
    if file_size == 0:
        print("ERROR: File is empty!")
        return False
    
    # Try to read the file
    try:
        with open(filepath, 'r') as f:
            content = f.read()
            print(f"Raw content length: {len(content)} characters")
            print(f"First 200 characters: {repr(content[:200])}")
            
            # Try to parse as JSON
            data = json.loads(content)
            print("SUCCESS: JSON parsed successfully!")
            print(f"JSON keys: {list(data.keys())}")
            
            # Check if it has the expected pose structure
            if 'pregrasp' in data:
                pose = data['pregrasp']
                print(f"Pregrasp pose: {pose}")
                required_keys = ['x', 'y', 'z', 'roll', 'pitch', 'yaw']
                missing_keys = [key for key in required_keys if key not in pose]
                if missing_keys:
                    print(f"WARNING: Missing keys in pregrasp pose: {missing_keys}")
                else:
                    print("SUCCESS: Pregrasp pose has all required keys")
            
            return True
            
    except json.JSONDecodeError as e:
        print(f"ERROR: JSON parsing failed: {e}")
        return False
    except Exception as e:
        print(f"ERROR: File reading failed: {e}")
        return False

if __name__ == "__main__":
    # Try to find the poses.json file
    possible_paths = [
        "config/poses.json",
        "src/pick_and_place/config/poses.json",
        "/home/elian/ws_moveit2/src/pick_and_place/config/poses.json"
    ]
    
    for path in possible_paths:
        if os.path.exists(path):
            print(f"Found file at: {path}")
            debug_json_file(path)
            break
    else:
        print("Could not find poses.json file in common locations")
        print("Please provide the full path to the file:")
        if len(sys.argv) > 1:
            debug_json_file(sys.argv[1])
        else:
            print("Usage: python3 debug_file.py <path_to_poses.json>")
