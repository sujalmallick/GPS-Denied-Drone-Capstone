import re
import sys

def audit_log(log_path):
    with open(log_path, 'r', encoding='utf-8', errors='ignore') as f:
        lines = f.readlines()

    overfull_boxes = []
    underfull_boxes = []
    font_warnings = []
    
    i = 0
    while i < len(lines):
        line = lines[i]
        if 'Overfull \\hbox' in line:
            snippet = [line.strip()]
            for j in range(1, 5):
                if i + j < len(lines):
                    snippet.append(lines[i+j].strip())
            overfull_boxes.append('\n'.join(snippet))
        elif 'Underfull \\hbox' in line:
            underfull_boxes.append(line.strip())
        elif 'Missing character' in line or 'font' in line.lower() and 'warning' in line.lower():
            font_warnings.append(line.strip())
        i += 1

    print(f"=== AUDIT RESULTS FOR {log_path} ===")
    print(f"Total Overfull \\hbox: {len(overfull_boxes)}")
    print(f"Total Underfull \\hbox: {len(underfull_boxes)}")
    print(f"Font warnings: {len(font_warnings)}")
    print("\n--- OVERFULL HBOX DETAILS ---")
    for idx, box in enumerate(overfull_boxes, 1):
        print(f"[{idx}] {box}\n")

if __name__ == '__main__':
    audit_log('report/capstone_report.log')
