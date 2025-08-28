  
def build_planar_topology_cache(bm, threshold=0.001):

    cache = {
        'threshold': threshold,
        'face_to_edges': {},
        'edge_to_faces': {},
        'face_to_neighbors': {},
        'face_normals': {},
        'normal_groups': defaultdict(set)
    }
    
    bm.faces.ensure_lookup_table()
    bm.edges.ensure_lookup_table()

    # Build edge to faces mapping
    for edge in bm.edges:
        cache['edge_to_faces'][edge.index] = {f.index for f in edge.link_faces}
    
    # Build face relationships and normal groups
    for face in bm.faces:
        face_idx = face.index
        face_edges = {e.index for e in face.edges}
        cache['face_to_edges'][face_idx] = face_edges
        
        normal = face.normal.copy()
        cache['face_normals'][face_idx] = normal
        assign_normal_group(cache, face_idx, normal)

        # Find neighboring faces
        neighbor_faces = set()
        for edge_idx in face_edges:
            neighbor_faces.update(cache['edge_to_faces'][edge_idx])
        neighbor_faces.discard(face_idx)
        cache['face_to_neighbors'][face_idx] = neighbor_faces

    return cache

def assign_normal_group(cache, face_idx, normal):
    """
    Assign faces to normal groups based on a similarity threshold.
    
    Args:
        cache: The topology cache dictionary
        face_idx: Index of the face to assign
        normal: Normal vector of the face
    """
    threshold = cache['threshold']
    normal_groups = cache['normal_groups']
    
    for group_normal in list(normal_groups.keys()):
        if (normal - Vector(group_normal)).length < threshold:
            normal_groups[group_normal].add(face_idx)
            return
    normal_groups[normal.to_tuple()].add(face_idx)

def get_coplanar_neighbors(cache, face_idx, coplanarity_tolerance=None):
    """
    Get coplanar neighbors for a given face.
    
    Args:
        cache: The topology cache dictionary
        face_idx: Index of the face to find neighbors for
        coplanarity_tolerance: Optional override for threshold (uses cache threshold if None)
        
    Returns:
        set: Set of face indices that are coplanar neighbors
    """
    if coplanarity_tolerance is None:
        coplanarity_tolerance = cache['threshold']
    
    current_normal = cache['face_normals'][face_idx]
    potential_neighbors = set()
    
    for group_normal in cache['normal_groups']:
        if (current_normal - Vector(group_normal)).length < coplanarity_tolerance:
            potential_neighbors.update(cache['normal_groups'][group_normal])
    
    return potential_neighbors.intersection(cache['face_to_neighbors'][face_idx])

def determine_face_coplanarity(bm, coplanar_face_layer, coplanarity_tolerance, time_logs):
    
    time_logs.append(["1", time.time()])            
    # cache = PlanarTopologyCache(bm)
    
    # cache = build_planar_topology_cache(bm, threshold=0.001)
    
    time_logs.append(["2", time.time()])     
    current_group = len(bm.faces)  # Start group numbers after face indices
    processed_indices = set()

    # Initialize all valid faces with their index as default unique value
    for face in bm.faces:
        if face[coplanar_face_layer] > -1:
            face[coplanar_face_layer] = face.index
        else:
            processed_indices.add(face.index)
            
    cache = build_planar_topology_cache(bm, threshold=0.001)
    
    # Process faces to find coplanar groups
    face_indices = {f.index for f in bm.faces}
    for face_idx in face_indices:
        
        # Ignore nonplanar faces, or those already processed
        if face_idx in processed_indices:
            continue
        
        # Get all potential coplanar faces
        coplanar_indices = {face_idx}
        to_process = {face_idx}
        while to_process:
            current_idx = to_process.pop()
            processed_indices.add(current_idx)
            
            # Find connected coplanar neighbors
            coplanar_neighbors = get_coplanar_neighbors(cache, current_idx, coplanarity_tolerance)
            for neighbor_idx in coplanar_neighbors:
                if neighbor_idx not in processed_indices and neighbor_idx not in coplanar_indices:
                    coplanar_indices.add(neighbor_idx)
                    to_process.add(neighbor_idx)
        
        # Write coplanar group membership of each face to a custom attribute
        if len(coplanar_indices) > 1:
            for coplanar_idx in coplanar_indices:
                bm.faces[coplanar_idx][coplanar_face_layer] = current_group
            current_group += 1
            
    time_logs.append(["4", time.time()])  
    

    # remove "gaps" in the planar group index values- Values should range from 0 to N with no skips
    # If any faces are nonplanar, then their coplanar group is -1, and the value range should instead be -1 to (N-1)
    old_values = [face[coplanar_face_layer] for face in bm.faces]
    unique_group_ids = sorted(set(old_values))
    if -1 in unique_group_ids:
        unique_group_ids.remove(-1)
    value_map = {value: index + 1 for index, value in enumerate(unique_group_ids)}
    time_logs.append(["5", time.time()])  
    
    coplanar_face_map = {}
    for coplanar_id in value_map.values():
        coplanar_face_map[coplanar_id] = [] 
    
    # apply updated coplanars to faces
    for face in bm.faces:
        if face[coplanar_face_layer] != -1:
            new_group_id = value_map[face[coplanar_face_layer]]
            face[coplanar_face_layer] = new_group_id
            coplanar_face_map[new_group_id].append(face)
            
    return coplanar_face_map

-----------------------------------------------------------------------------








for face in bm.faces:
        if face[orig_coplanar_face_layer] < 1 and face[face_depth_index_layer] == 0:
            face[face_depth_index_layer] = 1
    
    coplanar_face_map = determine_face_coplanarity(bm, coplanar_face_layer, coplanarity_tolerance, time_logs)

    if is_for_original_object:
        for face in bm.faces:
            face[orig_coplanar_normal_layer] = face.normal
          
    else:
        
        # why am I doing this?
        for face in bm.faces:
            if face[coplanar_face_layer] == -1:
                for edge in face.edges:
                    edge[edge_invalid_layer] = 1
        
        
        # Handle overrides from geometry nodes for depth enum
        override_face_depth_layer = bm.faces.layers.int.get("custom_flatify_override_depthenum")
        if override_face_depth_layer is not None:
            for coplanar_id in coplanar_face_map:
                coplanar_override_values = set()
                coplanar_faces = coplanar_face_map[coplanar_id]
                for face in coplanar_faces:
                    coplanar_override_values.add(face[override_face_depth_layer])
                depth_enum_id = coplanar_faces[0][face_depth_index_layer]
                max_override = max(list(coplanar_override_values))
                if max_override > -1 and max_override != depth_enum_id:
                    for face in coplanar_faces:
                        face[face_depth_index_layer] = max_override
        
        # Handle overrides from geometry nodes for normal
        normal_length_threshold = 0.0001
        override_face_normal_layer = bm.faces.layers.float_vector.get("custom_flatify_override_normal")
        if override_face_normal_layer is not None:
            for coplanar_id in coplanar_face_map:
                coplanar_normal_override = None
                coplanar_faces = coplanar_face_map[coplanar_id]
                for face in coplanar_faces:
                    if face[override_face_normal_layer].length > 0.01:
                        new_override = face[override_face_normal_layer]
                        if coplanar_normal_override is not None and (coplanar_normal_override - new_override).length > normal_length_threshold:
                            print("competing normal overrides")
                        coplanar_normal_override = new_override
                        
                if coplanar_normal_override is not None:
                    if coplanar_normal_override.dot(coplanar_faces[0].normal) < 0:
                        for face in coplanar_faces:
                            face.normal_flip()
            
        # populate raw depth into face attribute based on Scene enum data
        for coplanar_id in coplanar_face_map:
            coplanar_faces = coplanar_face_map[coplanar_id]
            depth_enum_id = coplanar_faces[0][face_depth_index_layer]
            depth_raw_value = get_raw_depth_value_for_index(depth_enum_id, raise_exception_if_missing = True)
            
            # set depeval face attibutes
            for face in coplanar_faces:
                face[face_depth_index_layer] = depth_enum_id
                face[face_depth_layer] = depth_raw_value
