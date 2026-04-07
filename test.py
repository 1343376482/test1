import heapq

# 城市地图邻接表（实际路径代价 g(n)）
graph = {
    'Arad': {'Zerind': 75, 'Sibiu': 140, 'Timisoara': 118},
    'Zerind': {'Arad': 75, 'Oradea': 71},
    'Oradea': {'Zerind': 71, 'Sibiu': 151},
    'Sibiu': {'Arad': 140, 'Oradea': 151, 'Fagaras': 99, 'Rimnicu Vilcea': 80},
    'Timisoara': {'Arad': 118, 'Lugoj': 111},
    'Lugoj': {'Timisoara': 111, 'Mehadia': 70},
    'Mehadia': {'Lugoj': 70, 'Drobeta': 75},
    'Drobeta': {'Mehadia': 75, 'Craiova': 120},
    'Craiova': {'Drobeta': 120, 'Rimnicu Vilcea': 146, 'Pitesti': 138},
    'Rimnicu Vilcea': {'Sibiu': 80, 'Craiova': 146, 'Pitesti': 97},
    'Fagaras': {'Sibiu': 99, 'Bucharest': 211},
    'Pitesti': {'Rimnicu Vilcea': 97, 'Craiova': 138, 'Bucharest': 101},
    'Bucharest': {'Fagaras': 211, 'Pitesti': 101, 'Giurgiu': 90, 'Urziceni': 85},
    'Giurgiu': {'Bucharest': 90},
    'Urziceni': {'Bucharest': 85, 'Vaslui': 142, 'Hirsova': 98},
    'Hirsova': {'Urziceni': 98, 'Eforie': 86},
    'Eforie': {'Hirsova': 86},
    'Vaslui': {'Urziceni': 142, 'Iasi': 92},
    'Iasi': {'Vaslui': 92, 'Neamt': 87},
    'Neamt': {'Iasi': 87}
}

# 启发函数：到 Bucharest 的直线距离 h(n)
heuristic = {
    'Arad': 366, 'Bucharest': 0, 'Craiova': 160, 'Drobeta': 242, 'Eforie': 161,
    'Fagaras': 178, 'Giurgiu': 77, 'Hirsova': 151, 'Iasi': 226, 'Lugoj': 244,
    'Mehadia': 241, 'Neamt': 234, 'Oradea': 380, 'Pitesti': 98,
    'Rimnicu Vilcea': 193, 'Sibiu': 253, 'Timisoara': 329, 'Urziceni': 80,
    'Vaslui': 199, 'Zerind': 374
}

def a_star_search(graph: dict, start: str, goal: str, h: dict) -> tuple[list, int]:
    """
    A* 路径搜索算法优化版
    :param graph: 邻接表图
    :param start: 起点
    :param goal: 终点
    :param h: 启发函数
    :return: 最优路径 + 总代价
    """
    # 优先队列：(f_score, 当前节点)
    open_heap = []
    heapq.heappush(open_heap, (h[start], start))

    # 记录路径前驱
    came_from = {}
    
    # 起点到各点的实际代价
    g_score = {node: float('inf') for node in graph}
    g_score[start] = 0

    # 已处理节点集合（避免重复计算）
    closed_set = set()

    while open_heap:
        current_f, current = heapq.heappop(open_heap)

        # 到达目标，回溯路径
        if current == goal:
            path = []
            while current in came_from:
                path.append(current)
                current = came_from[current]
            path.append(start)
            path.reverse()
            return path, g_score[goal]

        # 已处理过则跳过
        if current in closed_set:
            continue
        closed_set.add(current)

        # 遍历邻居
        for neighbor, cost in graph[current].items():
            new_g = g_score[current] + cost

            # 仅当更优时更新
            if new_g < g_score[neighbor]:
                came_from[neighbor] = current
                g_score[neighbor] = new_g
                f_score = new_g + h[neighbor]
                heapq.heappush(open_heap, (f_score, neighbor))

    return [], float('inf')  # 无路径

# ==================== 主程序 ====================
if __name__ == '__main__':
    start = 'Arad'
    goal = 'Bucharest'
    path, total = a_star_search(graph, start, goal, heuristic)

    print(f"📌 起点：{start}")
    print(f"🎯 终点：{goal}")
    print("-" * 60)
    
    if path:
        print(f"✅ 最优路径：{' → '.join(path)}")
        print(f"💰 总代价：{total}")
    else:
        print("❌ 未找到可达路径")
