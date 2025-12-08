from ortools.linear_solver import pywraplp

def resolver_problema_corte(tam_barra, padroes, tam_cortes, demandas):

    num_padroes = len(padroes)
    num_itens = len(tam_cortes)

    desperdicios = []
    for padrao in padroes:
        total_usado = sum(padrao[i] * tam_cortes[i] for i in range(num_itens))
        desperdicio = tam_barra - total_usado
        desperdicios.append(desperdicio)

    melhor_solucao = None
    melhor_valor = float('inf')

    fila = []  
    fila.append([])  
    
    nos_explorados = 0

    caminho_log = "logs.txt"
    with open(caminho_log, "w") as f:
        f.write("=== INICIO DO LOG DO BRANCH AND BOUND ===\n")
        f.write(f"Tamanho da barra: {tam_barra}\n")
        f.write("=========================================\n\n")

    while fila:
        restricoes_adicionais = fila.pop() 
        
        nos_explorados += 1
        solver = pywraplp.Solver.CreateSolver('GLOP') 
        infinity = solver.infinity()
        if not solver:
            continue
        
        variaveis = []
        for j in range(num_padroes):
            variaveis.append(solver.NumVar(0, infinity, f'x{j+1}'))
        
        objetivo = solver.Objective()
        for j in range(num_padroes):
            objetivo.SetCoefficient(variaveis[j], desperdicios[j])
        objetivo.SetMinimization()
        
        for i in range(num_itens):
            restricao = solver.Constraint(demandas[i], solver.infinity())
            for j in range(num_padroes):
                restricao.SetCoefficient(variaveis[j], padroes[j][i])
        
        for (indice_var, tipo, valor) in restricoes_adicionais:
            if tipo == 'floor':
                restricao = solver.Constraint(-solver.infinity(), valor)
                restricao.SetCoefficient(variaveis[indice_var], 1)
            elif tipo == 'ceil':
                restricao = solver.Constraint(valor, solver.infinity())
                restricao.SetCoefficient(variaveis[indice_var], 1)
        
        status = solver.Solve()

        with open(caminho_log, "a") as f:
            f.write(f"--- Nó {nos_explorados} ---\n")
            if status == pywraplp.Solver.OPTIMAL:
                val_obj = objetivo.Value()
                f.write(f"Status: OTIMO\n")
                f.write(f"Custo (Desperdício): {val_obj:.4f}\n")
                f.write("Variáveis:\n")
                for j in range(num_padroes):
                    val_var = variaveis[j].solution_value()
                    f.write(f"  x{j+1} = {val_var:.4f}\n")
            else:
                f.write(f"Status: {status} (Inviável ou não ótimo)\n")
                f.write("Custo: N/A\n")
            f.write("---------------------\n")

        if status != pywraplp.Solver.OPTIMAL:
            continue
        
        valor_objetivo = objetivo.Value()
        print(f"Nó {nos_explorados}: Valor objetivo = {valor_objetivo:.2f}")
        
        if valor_objetivo >= melhor_valor:
            continue
        
        solucao = [variaveis[j].solution_value() for j in range(num_padroes)]
        eh_inteira = True
        indice_fracionario = -1
        max_fracao = 0
        
        for j in range(num_padroes):
            valor = solucao[j]
            fracao = valor - int(valor) 
            
            if fracao > 1e-6 and fracao < 1 - 1e-6:  
                eh_inteira = False
                if fracao > max_fracao:
                    max_fracao = fracao
                    indice_fracionario = j
        
        if eh_inteira:
            if valor_objetivo < melhor_valor:
                melhor_valor = valor_objetivo
                melhor_solucao = solucao.copy()
                print(f"-> Nova melhor solução inteira encontrada! Valor: {melhor_valor:.2f}")
        else:
            valor_fracionario = solucao[indice_fracionario]
            
            floor_valor = int(valor_fracionario)
            ceil_valor = floor_valor + 1
            
            novas_restricoes_floor = restricoes_adicionais.copy()
            novas_restricoes_floor.append((indice_fracionario, 'floor', floor_valor))
            fila.append(novas_restricoes_floor)
            
            novas_restricoes_ceil = restricoes_adicionais.copy()
            novas_restricoes_ceil.append((indice_fracionario, 'ceil', ceil_valor))
            fila.append(novas_restricoes_ceil)
    
    print(f"\nBranch and Bound concluído!")
    print(f"Nós explorados: {nos_explorados}")
    
    if melhor_solucao:
        print(f"\nSolução ótima:")
        print(f"Valor objetivo (desperdício): {melhor_valor:.2f}")
        print(f"\nQuantidade de barras por padrão:")
        for j in range(num_padroes):
            if melhor_solucao[j] > 0.5:
                print(f"  Padrão {j+1} {padroes[j]}: {int(round(melhor_solucao[j]))} barras")
        print(f"\nTotal de barras utilizadas: {int(round(sum(melhor_solucao)))}")
    else:
        print("Nenhuma solução viável encontrada.")
    
    resultado = {
        'status': pywraplp.Solver.OPTIMAL if melhor_solucao else pywraplp.Solver.INFEASIBLE,
        'padroes': padroes,
        'desperdicios': desperdicios,
        'variaveis': variaveis, 
        'solver': solver,
        'num_itens': num_itens,
        'demandas': demandas,
        'tam_cortes': tam_cortes,
        'tam_barra': tam_barra,
        'desperdicio_minimo': melhor_valor
    }

    return resultado

def exibir_modelo(resultado):
    padroes = resultado['padroes']
    desperdicios = resultado['desperdicios']
    num_itens = resultado['num_itens']
    demandas = resultado['demandas']

    print("\n--- MODELO DE PROGRAMACAO LINEAR ---\n")

    print("Minimizar:")
    termos_fo = []
    for j in range(len(padroes)):
        desperdicio_unitario = desperdicios[j]
        if desperdicio_unitario > 0:
            termos_fo.append(f"{desperdicio_unitario}x{j+1}")
        else:
            termos_fo.append(f"0x{j+1}")
    print("  " + " + ".join(termos_fo))

    print("\nSujeito a:")
    for i in range(num_itens):
        termos = []
        for j in range(len(padroes)):
            coef = padroes[j][i]
            if coef > 0:
                termos.append(f"{coef}x{j+1}")
        if termos:
            print(f"  {' + '.join(termos)} >= {demandas[i]}")

    print(f"\n  x1, ..., x{len(padroes)} >= 0 e inteiras")

    print("\n--- TIPO DO PROBLEMA ---")
    print("PLI (Programacao Linear Inteira)")

def exibir_solucao(resultado):
    pass