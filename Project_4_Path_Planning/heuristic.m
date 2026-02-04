function est = heuristic(current_node, goal_node)
    dx = current_node(1) - goal_node(1);
    dy = current_node(2) - goal_node(2);
    
    est = sqrt(dx^2 + dy^2);
end