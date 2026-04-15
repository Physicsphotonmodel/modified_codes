def strategy_pacman(self, current_node: Node, current_dir: Direction, remaining_time: float, unvisited: set, node_scores: dict) -> List[Node]:
        """
        Dynamic Greedy Strategy:
        Decides the NEXT best target path based on remaining time.
        If time is sufficient, maximizes CP value (Score/Time).
        If time is running out, prioritizes the nearest possible target (1/Time).
        """
        log.info(f"--- Decision Making | Remaining Time: {remaining_time:.1f}s ---")
        
        # Define a critical time threshold (e.g., 20 seconds left)
        # Below this, we care more about getting ANY points than HIGH points.
        TIME_CRITICAL = 20.0 
        
        best_target_idx = None
        best_path = []
        best_utility = -1.0  # We'll use 'utility' as a flexible CP value
        
        # We assume 'unvisited' is passed from the main controller to keep track of state
        if not unvisited:
            return []

        for target_idx in list(unvisited):
            target_node = self.node_dict.get(target_idx)
            temp_path = self.BFS_2(current_node, target_node)
            if not temp_path: continue

            est_time = self._estimate_time_cost(temp_path, current_dir)
            
            # Basic safety check: Can we even reach this node?
            if est_time > remaining_time:
                continue 

            # Calculate path score (only counting unvisited nodes in the path)
            path_score = sum(node_scores[n.index] for n in temp_path[1:] if n.index in unvisited)
            
            # --- Dynamic Strategy Logic ---
            if remaining_time > TIME_CRITICAL:
                # Normal Mode: High CP (Score per unit of time)
                utility = path_score / est_time if est_time > 0 else 0
            else:
                # Emergency Mode: Distance Priority
                # We use 1/est_time so that smaller time costs result in higher utility.
                # We still multiply by a small weight of score to break ties.
                utility = (1.0 / est_time) + (path_score * 0.01)

            if utility > best_utility:
                best_utility = utility
                best_target_idx = target_idx
                best_path = temp_path

        if best_target_idx is None:
            log.info("No reachable targets within remaining time.")
            return []

        log.info(f"Next Target: Node {best_target_idx} | Utility: {best_utility:.2f}")
        return best_path