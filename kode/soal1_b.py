def interpolation_search(A, K):
    i, j = 0, len(A) - 1
    # perbaikan 2: pastikan K berada di rentang [A[i], A[j]] agar mid selalu di [i, j]
    while i <= j and A[i] <= K <= A[j]:
        if A[i] == A[j]:          # perbaikan 1: cegah pembagian dengan nol
            mid = i
        else:
            mid = i + (j - i) * (K - A[i]) // (A[j] - A[i])

        if A[mid] == K:
            return mid
        elif A[mid] < K:
            i = mid + 1           # perbaikan 3: geser batas bawah agar tidak mengulangi mid
        else:
            j = mid - 1
    return -1


P = [12, 19, 27, 33, 41, 48, 56, 62, 70, 77, 85, 93]
Q = [2, 3, 5, 6, 8, 9, 11, 12, 14, 15, 17, 2048]

# Bukti eksekusi varian d1 = 9 (KP = 70, KQ = 14) + kasus tidak ada & edge cases
uji = [
    ("P", P, 70, "KP (ada di P)"),
    ("Q", Q, 14, "KQ (ada di Q)"),
    ("P", P, 65, "tidak ada di P, dulunya infinite loop"),
    ("Q", Q, 13, "tidak ada di Q"),
    ("P", P, 200, "di luar rentang, dulunya IndexError"),
    ("[5]", [5], 5, "1 elemen, dulunya ZeroDivisionError"),
]

for nama, arr, target, ket in uji:
    idx = interpolation_search(arr, target)
    print(f"Cari {target:>3} di {nama:<3} -> idx (0-based): {idx:>2}  # {ket}")