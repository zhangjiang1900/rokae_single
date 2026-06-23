import yaml
import argparse

class CompactListDumper(yaml.Dumper):
    """自定义YAML Dumper，确保列表使用紧凑格式"""
    def write_sequence(self, tag, sequence, flow_style=None):
        # 对于4x4矩阵的内层列表，强制使用流式格式（方括号）
        if (isinstance(sequence, list) and len(sequence) == 4 and 
            all(isinstance(item, list) and len(item) == 4 for item in sequence)):
            return super().write_sequence(tag, sequence, flow_style=True)
        
        # 对于其他列表，根据内容长度决定格式
        if flow_style is None:
            # 短列表使用流式格式
            if all(isinstance(item, (int, float)) and len(sequence) <= 6 for item in sequence):
                flow_style = True
            else:
                flow_style = False
        return super().write_sequence(tag, sequence, flow_style)

def format_yaml_file(file_path):
    """格式化指定路径的YAML文件"""
    try:
        # 读取YAML文件
        with open(file_path, 'r') as f:
            data = yaml.safe_load(f) or {}
        
        # 处理4x4矩阵，确保数值精度一致
        def process_matrix(matrix):
            if isinstance(matrix, list) and len(matrix) == 4:
                return [
                    [round(float(num), 6) for num in row] 
                    if isinstance(row, list) and len(row) == 4 
                    else row 
                    for row in matrix
                ]
            return matrix
        
        # 递归处理所有数据
        def recursive_process(data):
            if isinstance(data, dict):
                return {k: recursive_process(v) for k, v in data.items()}
            elif isinstance(data, list):
                # 检查是否为4x4矩阵
                if len(data) == 4 and all(isinstance(item, list) and len(item) == 4 for item in data):
                    return process_matrix(data)
                return [recursive_process(item) for item in data]
            return data
        
        # 处理数据
        processed_data = recursive_process(data)
        
        # 写回格式化后的YAML
        with open(file_path, 'w') as f:
            yaml.dump(
                processed_data,
                f,
                Dumper=CompactListDumper,
                sort_keys=False,
                default_flow_style=None,
                allow_unicode=True
            )
        
        print(f"成功格式化YAML文件: {file_path}")
        return True
    
    except Exception as e:
        print(f"格式化YAML文件失败: {str(e)}")
        return False

if __name__ == "__main__":
    # 解析命令行参数
    parser = argparse.ArgumentParser(description='按照指定格式格式化YAML文件')
    # parser.add_argument('file_path', help='YAML文件的路径')
    parser.add_argument('file_path', help='YAML文件的路径')
    args = parser.parse_args()
    
    # 执行格式化
    format_yaml_file(args.file_path)
    